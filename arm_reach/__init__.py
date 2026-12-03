# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Two-arm reach policy of the wheeled robots (G1-D, H2-D, R1-A7-D): TCP goal poses in, arm joint targets out.

A learned policy, not inverse kinematics: one network (the actor) moves both arms to commanded 6D TCP poses at 50 Hz
and avoids the body, the other arm and perceived obstacle boxes (safety layer: CBF projection, jerk-limited command
filter); a second small network (the config net) predicts each arm's goal configuration once per new goal (a policy
input). Trained in Isaac Lab and checked in MuJoCo / on the real G1-D in the g1d_scene_starter project.

Vendored from /home/unitree/newDisk/g1d_scene_starter (2026-11-24): ``core/`` = g1d_scene_core (unchanged but the
URDF cache directory), ``policy.py`` = g1d_deploy/bimanual_policy.py (+ network back ends), ``robots/`` = the robot
specs of the packages (URDF paths point at this repository's assets/urdf: kinematics identical to the training URDFs,
checked joint by joint). The model packages are in ``assets/arm_reach/<package>/`` (git-ignored like all assets):
deploy_config.json, equivalence.json, actor.pt / config_net.pt (TorchScript / torch, as exported), actor.onnx /
config_net.onnx (python -m arm_reach.export), trt/<gpu>_<sm>_<trt>_<precision>/*.engine (TensorRT, built per GPU).

    from arm_reach import load_policy
    pol = load_policy("h2d_dex1_grip_v2", backend="onnx")       # torch | onnx | trt
    targets = pol.step(motor_q, motor_dq, lift, grippers, goals, obstacles)   # every pol.dt (0.02 s)

See arm_reach/policy.py for the inputs (lowstate slots, base-frame goals [2, 7], obstacle boxes [K, 11]) and
python -m arm_reach.infer for a closed-loop demo / benchmark / back-end comparison.

The robot spec is process-global (ARM_ROBOT is read when arm_reach.core is imported): one robot type per process.
"""
from __future__ import annotations

import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODELS_DIR = os.path.join(REPO, "assets", "arm_reach")

# one package per robot (the best of g1d_scene_starter/docs/training_summary.md; G1-D: g1d_dex1_grip_v1, not the
# older real-validated bimanual_coll400). package -> robot spec (arm_reach/robots/<spec>.yaml; its collision model key must equal the package's
# robot_model_md5), robot of this simulator, end effector, note
PACKAGES = {
    "g1d_dex1_grip_v1": {"spec": "g1d_dex1_grip", "robot": "g1d", "ee": "dex1",
                         "note": "G1-D Dex1, TCP along the gripper (set_tool_spec); recommended, real test pending"},
    "h2d_dex1_grip_v2": {"spec": "h2d_dex1_grip", "robot": "h2d", "ee": "dex1",
                         "note": "H2-D Dex1, TCP along the gripper; MuJoCo checked, real test pending"},
    "r1d_dex1_grip_v1": {"spec": "r1d_dex1_grip", "robot": "r1a7d", "ee": "dex1",
                         "note": "R1-A7-D (R1-D) Dex1, TCP along the gripper; MuJoCo checked"},
}
DEFAULT_PACKAGE = {"g1d": "g1d_dex1_grip_v1", "h2d": "h2d_dex1_grip_v2", "r1a7d": "r1d_dex1_grip_v1"}


def package_dir(name: str) -> str:
    if name not in PACKAGES:
        raise KeyError(f"unknown package {name!r}; known: {', '.join(PACKAGES)}")
    return os.path.join(MODELS_DIR, name)


def select_robot(package: str) -> str:
    """Set ARM_ROBOT for the package's robot spec - before arm_reach.core is imported (it is read once)."""
    global _LOADED_SPEC
    import sys

    spec = PACKAGES[package]["spec"]
    if "arm_reach.core.robot_spec" in sys.modules and _LOADED_SPEC not in (None, spec):
        raise RuntimeError(f"arm_reach.core is loaded for {_LOADED_SPEC!r}; package {package} needs {spec!r} "
                           "(one robot type per process)")
    os.environ["ARM_ROBOT"] = _LOADED_SPEC = spec
    return spec


_LOADED_SPEC = None


def load_policy(package: str, backend: str = "onnx", **backend_kw):
    """The policy of a package with the given network back end (torch | onnx | trt)."""
    select_robot(package)
    from arm_reach.policy import G1DBimanualPolicy

    return G1DBimanualPolicy.load(package_dir(package), backend=backend, **backend_kw)
