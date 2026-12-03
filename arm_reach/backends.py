# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Network back ends of the two-arm reach policy: the same callable for the actor and the goal-configuration
predictor (config net), whatever runs it.

    torch  the exported TorchScript actor.pt / config_net.pt (reference; what the package was validated with)
    onnx   actor.onnx / config_net.onnx with ONNX Runtime - portable: the same file runs on any CPU / GPU / Jetson,
           nothing to rebuild
    trt    TensorRT engine built from the ONNX file. An engine is tied to the GPU (compute capability) and the
           TensorRT version, so engines live in trt/<tag>/ (tag = GPU, compute capability, TensorRT version,
           precision) and a missing one is built from the ONNX file on first use (seconds) and cached

Every back end takes and returns float32 CPU torch tensors ([N, obs_dim] -> [N, 7] for the actor, [N, 19] -> [N, 7]
for the config net), so arm_reach/policy.py does not care which one runs.
"""
from __future__ import annotations

import hashlib
import json
import os
from typing import Optional

import numpy as np
import torch

NETS = ("actor", "config_net")
BACKENDS = ("torch", "onnx", "trt")


class _Net:
    """Common interface: callable, .eval() (policy.py calls it), backend name."""

    backend = "?"
    is_backend = True

    def eval(self):
        return self

    def __call__(self, x: torch.Tensor) -> torch.Tensor:  # pragma: no cover - interface
        raise NotImplementedError


# ------------------------------------------------------------------------------------------------ TorchScript / torch
class TorchNet(_Net):
    backend = "torch"

    def __init__(self, module):
        self.module = module.eval()

    def __call__(self, x):
        with torch.no_grad():
            return self.module(x)


# ------------------------------------------------------------------------------------------------ ONNX Runtime
class OnnxNet(_Net):
    backend = "onnx"

    def __init__(self, path: str, providers: Optional[list] = None, threads: int = 1):
        import onnxruntime as ort

        so = ort.SessionOptions()
        so.intra_op_num_threads = threads  # batch 2: one thread is fastest and does not fight the simulator
        so.inter_op_num_threads = 1
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        avail = ort.get_available_providers()
        providers = [p for p in (providers or ["CUDAExecutionProvider", "CPUExecutionProvider"]) if p in avail]
        self.sess = ort.InferenceSession(path, so, providers=providers)
        self.input = self.sess.get_inputs()[0].name
        self.output = self.sess.get_outputs()[0].name
        self.providers = self.sess.get_providers()

    def __call__(self, x):
        y = self.sess.run([self.output], {self.input: np.ascontiguousarray(x.detach().cpu().numpy(), dtype=np.float32)})[0]
        return torch.from_numpy(y)


# ------------------------------------------------------------------------------------------------ TensorRT
def trt_tag(precision: str = "fp32") -> str:
    """Engine cache key of this machine: GPU name, compute capability, TensorRT version, precision."""
    import tensorrt as trt

    p = torch.cuda.get_device_properties(0)
    gpu = "".join(c if c.isalnum() else "_" for c in p.name).strip("_")
    return f"{gpu}_sm{p.major}{p.minor}_trt{trt.__version__}_{precision}"


def _md5(path: str) -> str:
    h = hashlib.md5()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def build_trt_engine(onnx_path: str, engine_path: str, max_batch: int = 2, precision: str = "fp32") -> dict:
    """ONNX -> serialized TensorRT engine (batch 1 .. max_batch, optimal 2) + <engine>.json describing it."""
    import tensorrt as trt

    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    flags = 0
    if hasattr(trt.NetworkDefinitionCreationFlag, "EXPLICIT_BATCH"):  # TensorRT < 10 (always explicit since 10)
        flags = 1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH)
    network = builder.create_network(flags)
    parser = trt.OnnxParser(network, logger)
    with open(onnx_path, "rb") as f:
        if not parser.parse(f.read()):
            raise RuntimeError("TensorRT cannot parse " + onnx_path + ": " +
                               "; ".join(str(parser.get_error(i)) for i in range(parser.num_errors)))
    cfg = builder.create_builder_config()
    cfg.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 256 << 20)
    if precision == "fp16":
        cfg.set_flag(trt.BuilderFlag.FP16)
    elif precision != "fp32":
        raise ValueError("precision: fp32 | fp16")
    inp = network.get_input(0)
    dim = int(inp.shape[1])
    prof = builder.create_optimization_profile()
    prof.set_shape(inp.name, (1, dim), (2, dim), (max_batch, dim))
    cfg.add_optimization_profile(prof)
    blob = builder.build_serialized_network(network, cfg)
    if blob is None:
        raise RuntimeError("TensorRT engine build failed for " + onnx_path)
    os.makedirs(os.path.dirname(engine_path), exist_ok=True)
    with open(engine_path, "wb") as f:
        f.write(bytes(blob))
    p = torch.cuda.get_device_properties(0)
    meta = {"onnx": os.path.basename(onnx_path), "onnx_md5": _md5(onnx_path), "tensorrt": trt.__version__,
            "gpu": p.name, "compute_capability": f"{p.major}.{p.minor}", "precision": precision,
            "input": inp.name, "input_dim": dim, "max_batch": max_batch}
    with open(engine_path + ".json", "w") as f:
        json.dump(meta, f, indent=1)
    return meta


class TrtNet(_Net):
    """TensorRT engine; input / output buffers are CUDA torch tensors (no extra CUDA Python package needed)."""

    backend = "trt"

    def __init__(self, onnx_path: str, engine_dir: str, precision: str = "fp32", max_batch: int = 2):
        import tensorrt as trt

        if not torch.cuda.is_available():
            raise RuntimeError("TensorRT back end needs a CUDA GPU")
        name = os.path.splitext(os.path.basename(onnx_path))[0]
        self.engine_path = os.path.join(engine_dir, trt_tag(precision), name + ".engine")
        meta_path = self.engine_path + ".json"
        stale = True
        if os.path.isfile(self.engine_path) and os.path.isfile(meta_path):
            stale = json.load(open(meta_path)).get("onnx_md5") != _md5(onnx_path)  # ONNX re-exported since
        if stale:
            print(f"[arm_reach] building TensorRT engine {self.engine_path} (once per GPU / TensorRT version)")
            build_trt_engine(onnx_path, self.engine_path, max_batch, precision)
        self.runtime = trt.Runtime(trt.Logger(trt.Logger.WARNING))
        with open(self.engine_path, "rb") as f:
            self.engine = self.runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"cannot load {self.engine_path} (built for another GPU / TensorRT? delete it to rebuild)")
        self.ctx = self.engine.create_execution_context()
        names = [self.engine.get_tensor_name(i) for i in range(self.engine.num_io_tensors)]
        self.inp = next(n for n in names if self.engine.get_tensor_mode(n) == trt.TensorIOMode.INPUT)
        self.out = next(n for n in names if self.engine.get_tensor_mode(n) == trt.TensorIOMode.OUTPUT)
        self.max_batch = max_batch
        self.stream = torch.cuda.Stream()
        self._bufs = {}

    def __call__(self, x):
        n = int(x.shape[0])
        if n > self.max_batch:  # beyond the engine's optimisation profile: in chunks
            return torch.cat([self(x[i:i + self.max_batch]) for i in range(0, n, self.max_batch)])
        if n not in self._bufs:
            self.ctx.set_input_shape(self.inp, tuple(x.shape))
            xin = torch.empty(tuple(x.shape), dtype=torch.float32, device="cuda")
            yout = torch.empty(tuple(self.ctx.get_tensor_shape(self.out)), dtype=torch.float32, device="cuda")
            self._bufs[n] = (xin, yout)
        xin, yout = self._bufs[n]
        self.ctx.set_input_shape(self.inp, tuple(x.shape))
        with torch.cuda.stream(self.stream):
            xin.copy_(x, non_blocking=False)
            self.ctx.set_tensor_address(self.inp, xin.data_ptr())
            self.ctx.set_tensor_address(self.out, yout.data_ptr())
            self.ctx.execute_async_v3(self.stream.cuda_stream)
            y = yout.cpu()
        return y


# ------------------------------------------------------------------------------------------------ loading
def load_net(pkg_dir: str, net: str, backend: str = "onnx", **kw) -> _Net:
    """``net`` (actor | config_net) of the package in ``pkg_dir`` with ``backend``."""
    if net not in NETS:
        raise ValueError(f"net: {' | '.join(NETS)}")
    if backend == "torch":
        if net == "actor":
            return TorchNet(torch.jit.load(os.path.join(pkg_dir, "actor.pt"), map_location="cpu"))
        from arm_reach.core.config_net import load_config_net

        return TorchNet(load_config_net(os.path.join(pkg_dir, "config_net.pt"), "cpu"))
    onnx_path = os.path.join(pkg_dir, net + ".onnx")
    if not os.path.isfile(onnx_path):
        raise FileNotFoundError(f"{onnx_path} missing: python -m arm_reach.export --package {os.path.basename(pkg_dir)}")
    if backend == "onnx":
        return OnnxNet(onnx_path, kw.get("providers"), kw.get("threads", 1))
    if backend == "trt":
        return TrtNet(onnx_path, os.path.join(pkg_dir, "trt"), kw.get("precision", "fp32"))
    raise ValueError(f"backend: {' | '.join(BACKENDS)}")
