# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Robots and end effectors: launch flags, DDS topics, motor labels, mobile base layout.

The same DDS topics exist on the real robot (domain 0) and in the simulator (domain 1), see README "DDS topics per
robot". Message types are referenced by name and resolved in the DDS worker (launcher/dds_worker.py), so this module
can be imported without unitree_sdk2py.
"""

from __future__ import annotations

ARM7 = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
LEG6_G1 = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll"]
LEG6_H12 = ["hip_yaw", "hip_pitch", "hip_roll", "knee", "ankle_pitch", "ankle_roll"]


def _arms(offset_left: int, offset_right: int) -> dict:
    out = {}
    for i, n in enumerate(ARM7):
        out[offset_left + i] = f"left_{n}"
        out[offset_right + i] = f"right_{n}"
    return out


def _legs(names) -> dict:
    out = {}
    for i, n in enumerate(names):
        out[i] = f"left_{n}"
        out[6 + i] = f"right_{n}"
    return out


END_EFFECTORS = {
    "dex1": {"label": "Dex1 夹爪", "task_tag": "Dex1", "flag": "--enable_dex1_dds"},
    "dex3": {"label": "Dex3 灵巧手", "task_tag": "Dex3", "flag": "--enable_dex3_dds"},
    "inspire": {"label": "Inspire 灵巧手", "task_tag": "Inspire", "flag": "--enable_inspire_dds"},
    "dex2_5": {"label": "Dex2-5 腱绳手", "task_tag": "Dex2_5", "flag": None},  # torque motors of rt/lowcmd
    "o6": {"label": "LinkerHand O6", "task_tag": "O6", "flag": "--enable_linkerhand_dds"},
}

# robot key == sim_main.py --robot_type
ROBOTS = {
    "g129": {
        "label": "G1 29-DoF",
        "task_tag": "G129",
        "desc": "人形，固定底座；Wholebody 任务可行走",
        "end_effectors": ["dex1", "dex3", "inspire"],
        "mobile": False,
        "motors": {**_legs(LEG6_G1), 12: "waist_yaw", 13: "waist_roll", 14: "waist_pitch", **_arms(15, 22)},
        "base": None,
    },
    "h1_2": {
        "label": "H1-2 27-DoF",
        "task_tag": "H12-27dof",
        "desc": "人形，固定底座",
        "end_effectors": ["inspire"],
        "mobile": False,
        "motors": {**_legs(LEG6_H12), 12: "torso", **_arms(13, 20)},
        "base": None,
    },
    "g1d": {
        "label": "G1-D",
        "task_tag": "G1D",
        "desc": "轮式底盘 + 升降柱 + 腰部 + 双臂",
        "end_effectors": ["dex1", "dex3"],
        "mobile": True,
        "motors": {12: "waist_yaw", 13: "waist_pitch", 14: "waist_pitch(state)", **_arms(15, 22),
                   31: "left_gripper", 33: "right_gripper"},
        # base: command / measured state topics and how to read them (physical units)
        "base": {
            "cmd_topic": "rt/cmd_vel_no_limit", "cmd_type": "Twist_",
            "cmd_lin": ("linear", "x", 1.0), "cmd_ang": ("angular", "z", 1.0),
            "state_topic": "rt/slamware_ros_sdk_server_node/odom", "state_type": "Odometry_",
            "lift_cmd_topic": "rt/cmd_hispeed", "lift_cmd_type": "Point32_", "lift_cmd": ("z", 1.0),
            "lift_state_topic": "rt/hispeed_state", "lift_state_type": "Point32_", "lift_height": ("y", 1.0),
            "normalized": False,
            "sysid_module": "g1d", "sysid_name": "G1D_SYSID",
        },
    },
    "h2d": {
        "label": "H2-D",
        "task_tag": "H2D",
        "desc": "轮式底盘 + 升降 + 腰部俯仰 + 头部 + 双臂",
        "end_effectors": ["dex1"],
        "mobile": True,
        # rt/lowcmd / rt/lowstate: arms 15..28, head 29 / 30. The waist pitch is not on them but on rt/waistpitchcmd /
        # rt/waistpitchstate (logical slot 14); the Dex1 grippers are wired externally (rt/dex1/*)
        "motors": {14: "waist_pitch(logical)", **_arms(15, 22), 29: "head_pitch", 30: "head_yaw"},
        "base": {
            # same interface as the G1-D, odometry on rt/agv/odom
            "cmd_topic": "rt/cmd_vel_no_limit", "cmd_type": "Twist_",
            "cmd_lin": ("linear", "x", 1.0), "cmd_ang": ("angular", "z", 1.0),
            "state_topic": "rt/agv/odom", "state_type": "Odometry_",
            "lift_cmd_topic": "rt/cmd_hispeed", "lift_cmd_type": "Point32_", "lift_cmd": ("z", 1.0),
            "lift_state_topic": "rt/hispeed_state", "lift_state_type": "Point32_", "lift_height": ("y", 1.0),
            "normalized": False,
            "sysid_module": "h2d", "sysid_name": "H2D_SYSID",
        },
    },
    "r1a7d": {
        "label": "R1-A7-D",
        "task_tag": "R1A7D",
        "desc": "轮式底盘 + 两级升降 + 腰部 + 头部 + 双臂",
        "end_effectors": ["dex1", "dex2_5"],
        "mobile": True,
        "motors": {12: "column", 13: "waist_yaw", **_arms(15, 22), 29: "head_pitch", 30: "head_yaw",
                   31: "left_hand_31", 32: "left_hand_32", 33: "right_hand_33", 34: "right_hand_34"},
        "base": {
            # rt/cmd_vel and rt/state_vel are NORMALIZED to [-1, 1] (linear.x * gear vmax, angular.z * 1.2 rad/s,
            # linear.z * lift speed)
            "cmd_topic": "rt/cmd_vel", "cmd_type": "Twist_",
            "cmd_lin": ("linear", "x", "vmax"), "cmd_ang": ("angular", "z", 1.2),
            "state_topic": "rt/state_vel", "state_type": "Twist_",
            "lift_cmd_topic": "rt/cmd_vel", "lift_cmd_type": "Twist_", "lift_cmd": ("linear.z", 1.0),
            "lift_state_topic": "rt/height_state", "lift_state_type": "Point32_", "lift_height": ("z", 0.001),
            "normalized": True,
            "gear_vmax": {"low": 0.5, "mid": 1.0, "high": 1.5},
            "sysid_module": "r1a7d", "sysid_name": "R1A7D_SYSID",
        },
    },
    "r17a": {
        "label": "R1-7A 单臂",
        "task_tag": "R17A",
        "desc": "固定 7 自由度单臂（桌面 / 立柱安装）",
        "end_effectors": ["dex1", "dex2_5", "o6"],
        "mobile": False,
        "motors": {**{i: f"J{i + 1}" for i in range(7)}, 31: "hand_31", 32: "hand_32"},
        "base": None,
    },
}

TASK_TAG_TO_ROBOT = {v["task_tag"]: k for k, v in ROBOTS.items()}
TASK_TAG_TO_EE = {v["task_tag"]: k for k, v in END_EFFECTORS.items()}


def get_robot(key: str) -> dict:
    """Profile of a robot (sim_main.py --robot_type). Robots the launcher has no profile for (added to the project
    later) get a generic one: launch, monitor (rt/lowcmd, rt/lowstate) and record work; motor names, mobile base
    and its calibration need an entry in ROBOTS."""
    if key in ROBOTS:
        return ROBOTS[key]
    return {"label": str(key).upper(), "task_tag": None, "desc": "项目中新增的机器人（启动器没有它的详细配置）",
            "end_effectors": [], "mobile": False, "motors": {}, "base": None, "generic": True}


def get_end_effector(key: str, flag: str | None = None) -> dict:
    """Profile of an end effector; unknown ones get a generic one (``flag``: their DDS switch, if any)."""
    if key in END_EFFECTORS:
        return END_EFFECTORS[key]
    return {"label": str(key), "task_tag": None, "flag": flag, "generic": True}


def hand_topics(ee: str) -> list:
    """(topic, type, kind) of an end effector's own DDS topics; kind: cmd | state."""
    if ee == "dex1":
        return [(f"rt/dex1/{s}/{k}", "MotorCmds_" if k == "cmd" else "MotorStates_", k)
                for s in ("left", "right") for k in ("cmd", "state")]
    if ee == "dex3":
        return [(f"rt/dex3/{s}/{k}", "HandCmd_" if k == "cmd" else "HandState_", k)
                for s in ("left", "right") for k in ("cmd", "state")]
    if ee == "inspire":
        return [("rt/inspire/cmd", "MotorCmds_", "cmd"), ("rt/inspire/state", "MotorStates_", "state")]
    if ee == "o6":
        return [(f"rt/linkerhand/{s}/{k}", "MotorCmds_" if k == "cmd" else "MotorStates_", k)
                for s in ("left", "right") for k in ("cmd", "state")]
    return []  # dex2_5: motors 31..34 of rt/lowcmd / rt/lowstate


def robot_topics(robot: str, ee: str | None) -> list:
    """All DDS topics (topic, type, kind) of a robot + end effector; kind: cmd | state."""
    r = get_robot(robot)
    out = [("rt/lowcmd", "LowCmd_", "cmd"), ("rt/lowstate", "LowState_", "state")]
    b = r.get("base")
    if b:
        seen = set()
        for t, ty, k in ((b["cmd_topic"], b["cmd_type"], "cmd"), (b["state_topic"], b["state_type"], "state"),
                         (b["lift_cmd_topic"], b["lift_cmd_type"], "cmd"),
                         (b["lift_state_topic"], b["lift_state_type"], "state")):
            if t not in seen:
                seen.add(t)
                out.append((t, ty, k))
    if robot in ("g1d", "h2d"):
        out += [("rt/waistpitchcmd", "HgMotorCmd_", "cmd"), ("rt/waistpitchstate", "HgMotorState_", "state")]
    if ee:
        out += hand_topics(ee)
    return out


# Dex1 gripper: the motor position of rt/lowcmd / rt/lowstate (internal wiring: slots below) and of rt/dex1/<side>/cmd
# / state (external wiring) is 0 (closed) .. DEX1_MOTOR_OPEN (open). Width between the finger pads at full opening [m]:
# the two finger joints' travel in the robot's URDF.
DEX1_MOTOR_OPEN = 5.4
DEX1_INTERNAL_SLOTS = {"g1d": {"right": 33, "left": 31}, "r1a7d": {"right": 33, "left": 31}}
DEX1_FULL_WIDTH = {"g1d": 0.082, "r1a7d": 0.082, "r17a": 0.082, "h2d": 0.089}
DEX1_FULL_WIDTH_DEFAULT = 0.088  # G1 / H1-2 Dex1-1 (finger joints -0.02 .. 0.024 m each)


def dex1_full_width(robot: str) -> float:
    return DEX1_FULL_WIDTH.get(robot, DEX1_FULL_WIDTH_DEFAULT)


# topics only the simulator has
SIM_ONLY_TOPICS = [("rt/sim_state", "String_", "state"), ("rt/rewards_state", "String_", "state")]


# robots the real-robot calibration (launcher page 3) supports; the others are not calibrated
CALIB_ROBOTS = ("g1d", "r1a7d", "h2d")


def motor_label(robot: str, idx: int) -> str:
    return get_robot(robot).get("motors", {}).get(idx, f"motor_{idx}")


def public_profiles(robot_types=(), end_effectors=()) -> dict:
    """JSON-serialisable view for the UI (configured robots + the given robot types / end effectors)."""
    keys = list(ROBOTS) + [k for k in robot_types if k not in ROBOTS]
    rob = {}
    for k in keys:
        v = get_robot(k)
        rob[k] = ({kk: vv for kk, vv in v.items() if kk != "motors"} | {"motors": {str(i): n for i, n in v["motors"].items()}}
                  | {"calib": k in CALIB_ROBOTS})
    ees = dict(END_EFFECTORS)
    for e in end_effectors:
        ees.setdefault(e, get_end_effector(e))
    return {"robots": rob, "end_effectors": ees}


# ------------------------------------------------------------------------------------------------ mobile base
# Physical units everywhere in the launcher: forward velocity [m/s], yaw rate [rad/s], lift command normalised to
# [-1, 1] (both robots), lift height [m]. The helpers below convert from / to each robot's topic encoding.
DEFAULT_GEAR = "mid"  # R1-A7-D speed gear: the simulator runs fixed in "mid" (robots/unitree_r1a7d.py R1A7D_GEAR)


def base_scales(robot: str, gear: str = DEFAULT_GEAR) -> tuple:
    """(linear scale, angular scale): physical value = message value * scale."""
    b = get_robot(robot)["base"]
    lin = b["cmd_lin"][2]
    if lin == "vmax":
        lin = b["gear_vmax"].get(gear, b["gear_vmax"]["low"])
    return float(lin), float(b["cmd_ang"][2])


def base_cmd_values(robot: str, gear: str, topic: str, ex: dict) -> dict:
    """{lin, ang, lift} (the keys present in this topic) of an extracted command message."""
    b = get_robot(robot)["base"]
    sl, sa = base_scales(robot, gear)
    out = {}
    if topic == b["cmd_topic"] and "lin" in ex:
        out["lin"], out["ang"] = ex["lin"][0] * sl, ex["ang"][2] * sa
    if topic == b["lift_cmd_topic"]:
        if "xyz" in ex:
            out["lift"] = ex["xyz"][2]
        elif "lin" in ex:
            out["lift"] = ex["lin"][2]
    return out


def base_state_values(robot: str, gear: str, topic: str, ex: dict) -> dict:
    """{lin, ang} or {height} of an extracted state message."""
    b = get_robot(robot)["base"]
    sl, sa = base_scales(robot, gear)
    out = {}
    if topic == b["state_topic"] and "lin" in ex:
        if b["normalized"]:
            out["lin"], out["ang"] = ex["lin"][0] * sl, ex["ang"][2] * sa
        else:
            out["lin"], out["ang"] = ex["lin"][0], ex["ang"][2]
        if "pos" in ex:
            out["x"], out["y"], out["yaw"] = ex["pos"][0], ex["pos"][1], ex["yaw"]
    if topic == b["lift_state_topic"] and "xyz" in ex:
        field, scale = b["lift_height"]
        out["height"] = ex["xyz"]["xyz".index(field)] * scale
    return out


def base_cmd_messages(robot: str, gear: str, lin: float, ang: float, lift: float) -> list:
    """[(topic, type, builder kwargs)] commanding the base / lift in physical units."""
    b = get_robot(robot)["base"]
    sl, sa = base_scales(robot, gear)
    clamp = lambda v: max(-1.0, min(1.0, v))
    if b["normalized"]:  # one Twist for base + lift
        return [(b["cmd_topic"], "Twist_", {"lin_x": clamp(lin / sl), "ang_z": clamp(ang / sa), "lin_z": clamp(lift)})]
    return [(b["cmd_topic"], "Twist_", {"lin_x": lin, "ang_z": ang}),
            (b["lift_cmd_topic"], "Point32_", {"z": clamp(lift)})]
