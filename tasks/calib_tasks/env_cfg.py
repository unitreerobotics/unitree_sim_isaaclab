# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Empty calibration environments of the wheeled robots (G1-D, R1-A7-D, H2-D): ground plane, light and the robot.

Used by the launcher's real-robot calibration (launcher/calib.py, launcher/arm_excite.py): the arm excitation runs
on the real robot (surroundings cleared) and in the simulator at the same time, so the simulator must not have a
table or objects within the arms' reach either. Robot, actuators, joint identification (robots/sysid), observations
and DDS are those of the robot's reference task (the same as every other task of that robot), only the scene differs.

The lift starts at the height given by the environment variable UNITREE_CALIB_LIFT [m] (the launcher sets it to the
real robot's measured height when it starts this task), else at the arm excitation's preview height.
These tasks are hidden from the launcher's task list (``"hidden": True`` in their gym.register metadata).
"""

from __future__ import annotations

import os

from isaaclab.utils import configclass

from tasks.common_scene.usd_scene import apply_usd_task
from tasks.g1d_tasks.pick_place_cylinder_g1d_dex1.pickplace_cylinder_g1d_dex1_joint_env_cfg import PickPlaceG1DDEX1JointEnvCfg
from tasks.g1d_tasks.pick_place_cylinder_g1d_dex3.pickplace_cylinder_g1d_dex3_joint_env_cfg import PickPlaceG1DDEX3JointEnvCfg
from tasks.h2d_tasks.pick_place_cylinder_h2d_dex1.pickplace_cylinder_h2d_dex1_joint_env_cfg import PickPlaceH2DDEX1JointEnvCfg
from tasks.r1a7d_tasks.pick_place_cylinder_r1a7d_dex1.pickplace_cylinder_r1a7d_dex1_joint_env_cfg import PickPlaceR1A7DDEX1JointEnvCfg
from tasks.r1a7d_tasks.pick_place_cylinder_r1a7d_dex2_5.pickplace_cylinder_r1a7d_dex2_5_joint_env_cfg import PickPlaceR1A7DDEX25JointEnvCfg

# robot: root height that puts the wheels / chassis on the floor, lift joints (height = sum, or joint - zero), preview
# lift height [m] (launcher/arm_excite.py ROBOTS[...]["lift"]["preview"])
ROBOTS = {
    "g1d": {"z": 0.1114, "lift": ("LZ_mt_Joint", "LZ_it_Joint"), "zero": 0.0, "max": 0.42, "preview": 0.0},
    "r1a7d": {"z": 0.155, "lift": ("lift_stage1_joint", "lift_stage2_joint"), "zero": 0.0, "max": 0.85, "preview": 0.35},
    "h2d": {"z": 0.0861, "lift": ("waist_heave_joint",), "zero": -0.45, "max": 0.45, "preview": 0.15},
}


def lift_joint_pos(robot: str) -> dict:
    r = ROBOTS[robot]
    try:
        h = float(os.environ.get("UNITREE_CALIB_LIFT", ""))
    except ValueError:
        h = r["preview"]
    h = min(max(h, 0.0), r["max"])
    if r["zero"] == 0.0:
        return {n: h / len(r["lift"]) for n in r["lift"]}
    return {n: h + r["zero"] for n in r["lift"]}


def spec(robot: str) -> dict:
    return {
        "name": "Calib-Empty",
        "scene_usd": None,  # no scene
        "ground": True,
        "dome_light": 3000.0,
        "dome_color": [0.75, 0.75, 0.75],
        "robot_metallic": True,  # open sky: keep the reference finish
        "robots": {robot: {"pos": [0.0, 0.0, ROBOTS[robot]["z"]], "yaw_deg": 0.0, "joint_pos": lift_joint_pos(robot)}},
    }


def _make(reference, robot: str):
    @configclass
    class CalibEnvCfg(reference):
        def __post_init__(self):
            super().__post_init__()
            apply_usd_task(self, spec(robot), robot)

    CalibEnvCfg.__name__ = CalibEnvCfg.__qualname__ = f"CalibEmpty{reference.__name__}"
    return CalibEnvCfg


CalibG1DDex1EnvCfg = _make(PickPlaceG1DDEX1JointEnvCfg, "g1d")
CalibG1DDex3EnvCfg = _make(PickPlaceG1DDEX3JointEnvCfg, "g1d")
CalibR1A7DDex1EnvCfg = _make(PickPlaceR1A7DDEX1JointEnvCfg, "r1a7d")
CalibR1A7DDex25EnvCfg = _make(PickPlaceR1A7DDEX25JointEnvCfg, "r1a7d")
CalibH2DDex1EnvCfg = _make(PickPlaceH2DDEX1JointEnvCfg, "h2d")
