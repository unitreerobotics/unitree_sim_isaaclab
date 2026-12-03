# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Export the networks of the reach packages: TorchScript / torch -> ONNX (checked against the original), and
optionally ONNX -> TensorRT engines for this machine's GPU.

    python -m arm_reach.export                      # all packages: ONNX + check
    python -m arm_reach.export --package h2d_dex1_grip_v2
    <python with tensorrt> -m arm_reach.export --trt [--precision fp16]   # engines (+ check vs ONNX / TorchScript)

The ONNX files are portable (any CPU / GPU / Jetson with ONNX Runtime). A TensorRT engine only runs on the GPU type
(compute capability) and TensorRT version it was built with: build it on the target (arm_reach/backends.py also builds
a missing one on first use). Each run writes <package>/export_report.json.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from arm_reach import PACKAGES, package_dir  # noqa: E402

OPSET = 17
# Check of a converted network: its error against a float64 evaluation of the original network (max |difference|
# relative to max(1, |reference|)) may be at most TOL_FACTOR x the error the original float32 TorchScript has
# itself (other kernels sum in another order: 1e-6 .. 5e-5 here, the 1024-wide layers), at least TOL_FLOOR.
# fp16 engines: an absolute bound instead.
TOL_FACTOR, TOL_FLOOR = 3.0, 1e-5
TOL_FP16 = 5e-3


def _inputs(dim: int, n: int = 64, seed: int = 0) -> list:
    """Test batches: random (scaled like policy._optimize_actor) in batch sizes 1, 2 (what the policy uses) and 16."""
    g = torch.Generator().manual_seed(seed)
    return [torch.randn(b, dim, generator=g) * 3 for b in (1, 2, 2, 2, 16)] + [torch.randn(2, dim, generator=g) for _ in range(n)]


def _rel(a: torch.Tensor, b: torch.Tensor) -> float:
    return float((a - b).abs().max()) / max(1.0, float(b.abs().max()))


def _fp64(module):
    """float64 copy of the original network (reference for the error check)."""
    import copy

    return copy.deepcopy(module).double().eval()


def _errors(fn, module, ref64, dim: int) -> tuple:
    """(max rel error of fn vs float64, of the original float32 network vs float64, max rel diff fn vs original)."""
    e_fn = e_orig = d = 0.0
    for xi in _inputs(dim):
        with torch.no_grad():
            r64, r32 = ref64(xi.double()).float(), module(xi)
        y = fn(xi)
        e_fn, e_orig, d = max(e_fn, _rel(y, r64)), max(e_orig, _rel(r32, r64)), max(d, _rel(y, r32))
    return e_fn, e_orig, d


def _ok(e_fn: float, e_orig: float, precision: str = "fp32") -> bool:
    return e_fn <= (TOL_FP16 if precision == "fp16" else max(TOL_FACTOR * e_orig, TOL_FLOOR))


def _reference(pkg_dir: str):
    """(actor, config_net) as the package defines them, with their input sizes."""
    from arm_reach.core.config_net import load_config_net

    cfg = json.load(open(os.path.join(pkg_dir, "deploy_config.json")))
    actor = torch.jit.load(os.path.join(pkg_dir, "actor.pt"), map_location="cpu").eval()
    net = load_config_net(os.path.join(pkg_dir, cfg["config_net"]), "cpu")
    return {"actor": (actor, int(cfg["obs_dim"]), "obs"), "config_net": (net, 19, "x")}


def export_onnx(package: str) -> dict:
    import onnx
    import onnxruntime as ort

    d = package_dir(package)
    report = {}
    for name, (module, dim, in_name) in _reference(d).items():
        path = os.path.join(d, name + ".onnx")
        x = torch.zeros(2, dim)
        with torch.no_grad():
            torch.onnx.export(module, (x,), path, input_names=[in_name], output_names=["y"], opset_version=OPSET,
                              dynamic_axes={in_name: {0: "batch"}, "y": {0: "batch"}}, do_constant_folding=True,
                              dynamo=False)
        onnx.checker.check_model(onnx.load(path))
        sess = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
        e, e0, diff = _errors(lambda xi: torch.from_numpy(sess.run(None, {in_name: xi.numpy()})[0]), module,
                              _fp64(module), dim)
        ok = _ok(e, e0)
        report[name] = {"onnx": os.path.basename(path), "bytes": os.path.getsize(path), "input": [in_name, dim],
                        "max_rel_err_vs_fp64": e, "torch_fp32_max_rel_err_vs_fp64": e0,
                        "max_rel_diff_vs_torch": diff, "ok": ok}
        print(f"  {package}/{name}.onnx: error vs float64 {e:.2e} (TorchScript float32 itself {e0:.2e}), "
              f"diff vs TorchScript {diff:.2e}: {'ok' if ok else 'FAIL'}")
    return report


def export_trt(package: str, precision: str = "fp32") -> dict:
    from arm_reach.backends import OnnxNet, TrtNet, trt_tag  # noqa: F401

    d = package_dir(package)
    report = {"tag": trt_tag(precision)}
    for name, (module, dim, _) in _reference(d).items():
        onnx_path = os.path.join(d, name + ".onnx")
        eng_dir = os.path.join(d, "trt")
        eng = os.path.join(eng_dir, trt_tag(precision), name + ".engine")
        for p in (eng, eng + ".json"):  # rebuild
            if os.path.exists(p):
                os.remove(p)
        t0 = time.time()
        net = TrtNet(onnx_path, eng_dir, precision)
        build_s = time.time() - t0
        e, e0, diff = _errors(net, module, _fp64(module), dim)
        try:  # also against the ONNX file through ONNX Runtime, if installed in this environment
            ox = OnnxNet(onnx_path, ["CPUExecutionProvider"])
            worst_o = max(_rel(net(xi), ox(xi)) for xi in _inputs(dim))
        except ImportError:
            worst_o = None
        xi = torch.randn(2, dim)
        for _ in range(20):
            net(xi)
        t0 = time.perf_counter()
        for _ in range(200):
            net(xi)
        ms = (time.perf_counter() - t0) / 200 * 1000
        ok = _ok(e, e0, precision)
        report[name] = {"engine": os.path.relpath(eng, d), "build_s": round(build_s, 1), "max_rel_err_vs_fp64": e,
                        "torch_fp32_max_rel_err_vs_fp64": e0, "max_rel_diff_vs_torch": diff,
                        "max_rel_diff_vs_onnx": worst_o, "ms_per_call_batch2": round(ms, 3), "ok": ok}
        print(f"  {package}/{name} TensorRT {precision}: error vs float64 {e:.2e} (TorchScript float32 {e0:.2e}), "
              f"diff vs TorchScript {diff:.2e}, vs ONNX {'-' if worst_o is None else f'{worst_o:.2e}'}, {ms:.3f} ms/call: {'ok' if ok else 'FAIL'}")
    return report


def trt_tag_of(precision: str) -> str:
    from arm_reach.backends import trt_tag

    return trt_tag(precision)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--package", action="append", help="package (repeatable; default: all)")
    ap.add_argument("--trt", action="store_true", help="build + check TensorRT engines (needs tensorrt)")
    ap.add_argument("--no-onnx", action="store_true", help="skip the ONNX export (use the existing files)")
    ap.add_argument("--precision", default="fp32", choices=("fp32", "fp16"))
    a = ap.parse_args()
    bad = False
    for pkg in a.package or list(PACKAGES):
        d = package_dir(pkg)
        if not os.path.isfile(os.path.join(d, "actor.pt")):
            print(f"  {pkg}: no package in {d} (copy it from g1d_scene_starter/deploy/{pkg})")
            bad = True
            continue
        rp = os.path.join(d, "export_report.json")
        report = json.load(open(rp)) if os.path.isfile(rp) else {}
        if not a.no_onnx:
            report["onnx"] = export_onnx(pkg)
            report["onnx_exported"] = time.strftime("%Y-%m-%d %H:%M:%S")
            report["torch"] = torch.__version__
        if a.trt:
            r = export_trt(pkg, a.precision)
            report.setdefault("trt", {})[r.pop("tag")] = {**r, "built": time.strftime("%Y-%m-%d %H:%M:%S")}
        json.dump(report, open(rp, "w"), indent=1)
        bad |= not all(v.get("ok", True) for v in report.get("onnx", {}).values())
        if a.trt:
            bad |= not all(v.get("ok", True) for v in report["trt"][trt_tag_of(a.precision)].values() if isinstance(v, dict))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
