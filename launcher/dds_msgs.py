# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""DDS message types of the robots: resolve by name, extract numbers, build commands.

Only imports unitree_sdk2py IDL types (pure Python, no DDS participant), so it is used both by the DDS worker
process and by the analysis in the launcher process.
"""

from __future__ import annotations

import math
import re
import struct
from typing import Any, Dict, Iterator, List, Tuple

from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import Point32_, Twist_
from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandCmd_, HandState_, LowCmd_, LowState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import MotorCmd_ as HgMotorCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import MotorState_ as HgMotorState_

TYPES = {
    "LowCmd_": LowCmd_, "LowState_": LowState_, "Twist_": Twist_, "Point32_": Point32_, "Odometry_": Odometry_,
    "MotorCmds_": MotorCmds_, "MotorStates_": MotorStates_, "HandCmd_": HandCmd_, "HandState_": HandState_,
    "HgMotorCmd_": HgMotorCmd_, "HgMotorState_": HgMotorState_, "String_": String_,
}

_TASK_RE = re.compile(r'"task_name"\s*:\s*"([^"]+)"')
REC_HEADER = struct.Struct("<dI")  # receive time [s, time.time()], payload length


def extract(type_name: str, msg: Any) -> Dict[str, Any]:
    """Numbers of a message (lists / floats), the same layout for the snapshot and the analysis."""
    if type_name == "LowState_":
        ms = msg.motor_state
        return {"q": [m.q for m in ms], "dq": [m.dq for m in ms], "tau": [m.tau_est for m in ms],
                "quat": list(msg.imu_state.quaternion), "gyro": list(msg.imu_state.gyroscope),
                "tick": int(msg.tick), "mode_machine": int(msg.mode_machine)}
    if type_name == "LowCmd_":
        mc = msg.motor_cmd
        return {"q": [m.q for m in mc], "dq": [m.dq for m in mc], "tau": [m.tau for m in mc], "kp": [m.kp for m in mc],
                "kd": [m.kd for m in mc], "mode": [m.mode for m in mc]}
    if type_name == "Twist_":
        return {"lin": [msg.linear.x, msg.linear.y, msg.linear.z], "ang": [msg.angular.x, msg.angular.y, msg.angular.z]}
    if type_name == "Point32_":
        return {"xyz": [msg.x, msg.y, msg.z]}
    if type_name == "Odometry_":
        p, o, tw = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        return {"pos": [p.x, p.y, p.z], "yaw": yaw, "lin": [tw.linear.x, tw.linear.y, tw.linear.z],
                "ang": [tw.angular.x, tw.angular.y, tw.angular.z]}
    if type_name in ("MotorCmds_",):
        return {"q": [m.q for m in msg.cmds], "tau": [m.tau for m in msg.cmds], "kp": [m.kp for m in msg.cmds]}
    if type_name in ("MotorStates_",):
        return {"q": [m.q for m in msg.states], "dq": [m.dq for m in msg.states], "tau": [m.tau_est for m in msg.states]}
    if type_name == "HandCmd_":
        return {"q": [m.q for m in msg.motor_cmd], "tau": [m.tau for m in msg.motor_cmd]}
    if type_name == "HandState_":
        return {"q": [m.q for m in msg.motor_state], "dq": [m.dq for m in msg.motor_state]}
    if type_name == "HgMotorCmd_":
        return {"q": [msg.q], "kp": [msg.kp], "mode": [msg.mode]}
    if type_name == "HgMotorState_":
        return {"q": [msg.q], "dq": [msg.dq], "tau": [msg.tau_est]}
    if type_name == "String_":
        out = {"text": msg.data[:200]}
        m = _TASK_RE.search(msg.data)  # rt/sim_state: {"init_state": {...}, "task_name": "..."}
        if m:
            out["task"] = m.group(1)
        return out
    return {}


# ------------------------------------------------------------------------------------------------ recordings
def rec_filename(side: str, topic: str) -> str:
    return f"{side}__{topic.strip('/').replace('/', '__')}.bin"


def write_record(f, t: float, payload: bytes):
    f.write(REC_HEADER.pack(t, len(payload)))
    f.write(payload)


def read_records(path: str) -> Iterator[Tuple[float, bytes]]:
    with open(path, "rb") as f:
        data = f.read()
    off, n = 0, len(data)
    hs = REC_HEADER.size
    while off + hs <= n:
        t, ln = REC_HEADER.unpack_from(data, off)
        off += hs
        if off + ln > n:
            break  # truncated tail (recording interrupted)
        yield t, data[off:off + ln]
        off += ln


_SERIES_VERSION = 2


def load_series(path: str, type_name: str, fields: List[str] | None = None) -> Tuple[List[float], Dict[str, list]]:
    """Times and extracted fields of a recorded topic (lists; load_arrays: numpy arrays, no copy)."""
    ts, cols = load_arrays(path, type_name, fields)
    return ts.tolist(), {k: v.tolist() if hasattr(v, "tolist") else v for k, v in cols.items()}


def load_arrays(path: str, type_name: str, fields: List[str] | None = None):
    """Times (numpy) and extracted fields (numpy arrays where regular, else lists) of a recorded topic.

    Decoding is slow (pure Python IDL: a 12 min arm excitation records 611 k rt/lowstate messages, 1.3 GB, ~100 s per
    pass, several GB of Python lists), so the decoded series (all fields, numpy arrays) is cached next to the
    recording (<file>.series.npz, rebuilt when the recording is newer) and every later read takes a second."""
    import os

    import numpy as np

    cache = f"{path}.series.npz"
    try:
        if os.path.isfile(cache) and os.path.getmtime(cache) >= os.path.getmtime(path):
            with np.load(cache, allow_pickle=False) as z:
                if int(z["_version"]) == _SERIES_VERSION and str(z["_type"]) == type_name:
                    keys = [k for k in z.files if not k.startswith("_") and k != "t"]
                    return z["t"], {k: z[k] for k in keys if fields is None or k in fields}
    except (OSError, ValueError, KeyError):
        pass
    ts, cols = _decode_series(path, type_name)
    try:
        arrays = {}
        for k, v in cols.items():
            try:
                arrays[k] = np.asarray(v)
                if arrays[k].dtype == object:
                    del arrays[k]
                elif arrays[k].dtype == np.float64:  # joint values: float32 is ample, halves the cache
                    arrays[k] = arrays[k].astype(np.float32)
            except (ValueError, TypeError):  # ragged
                pass
        tmp = cache + ".tmp.npz"
        np.savez(tmp, t=np.asarray(ts, float), _version=_SERIES_VERSION, _type=type_name, **arrays)
        os.replace(tmp, cache)
    except OSError:
        arrays = {}
    out = {}
    for k, v in cols.items():
        if fields is None or k in fields:
            out[k] = arrays[k] if k in arrays else v
    return np.asarray(ts, float), out


def _decode_series(path: str, type_name: str) -> Tuple[List[float], Dict[str, list]]:
    """Times and every extracted field of a recorded topic (decodes the whole file)."""
    fields = None
    cls = TYPES[type_name]
    ts, cols = [], {}
    for t, payload in read_records(path):
        try:
            v = extract(type_name, cls.deserialize(payload))
        except Exception:
            continue
        ts.append(t)
        for k, x in v.items():
            if fields is None or k in fields:
                cols.setdefault(k, []).append(x)
    return ts, cols


# ------------------------------------------------------------------------------------------------ commands
def twist(lin_x: float = 0.0, ang_z: float = 0.0, lin_z: float = 0.0):
    from unitree_sdk2py.idl.default import geometry_msgs_msg_dds__Twist_

    m = geometry_msgs_msg_dds__Twist_()
    m.linear.x, m.linear.z, m.angular.z = float(lin_x), float(lin_z), float(ang_z)
    return m


def point32(z: float = 0.0):
    from unitree_sdk2py.idl.default import geometry_msgs_msg_dds__Point32_

    m = geometry_msgs_msg_dds__Point32_()
    m.z = float(z)
    return m


def string(text: str):
    return String_(data=text)


def motor_cmds(q: float, kp: float = 5.0, kd: float = 0.05):
    """MotorCmds_ with one motor (an externally wired Dex1 gripper, rt/dex1/<side>/cmd): position q, unirobot's gains."""
    from unitree_sdk2py.idl.default import unitree_go_msg_dds__MotorCmd_

    c = unitree_go_msg_dds__MotorCmd_()
    c.mode, c.q, c.dq, c.tau, c.kp, c.kd = 1, float(q), 0.0, 0.0, float(kp), float(kd)
    m = MotorCmds_()
    m.cmds = [c]
    return m


def lowcmd_hold(q_now: List[float], targets: Dict[int, float], kp: float = 60.0, kd: float = 1.5,
                torque_only: Tuple[int, ...] = (), gains: Dict[int, Tuple[float, float]] | None = None):
    """LowCmd_ holding every motor at ``q_now`` except ``targets``; ``torque_only`` slots get mode 1, tau 0.
    ``gains``: (kp, kd) of single motors instead of ``kp`` / ``kd``."""
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.utils.crc import CRC

    m = unitree_hg_msg_dds__LowCmd_()
    for i, mc in enumerate(m.motor_cmd):
        mc.mode = 1
        if i in torque_only:
            mc.q = mc.kp = mc.kd = mc.tau = 0.0
            continue
        mc.q = float(targets.get(i, q_now[i] if i < len(q_now) else 0.0))
        mc.dq, mc.tau, (mc.kp, mc.kd) = 0.0, 0.0, (gains or {}).get(i, (kp, kd))
    m.crc = CRC().Crc(m)
    return m


_CRC = None


def lowcmd_motors(q_now: List[float], motors: Dict[int, Tuple[float, float, float, float]], mode_machine: int = 0):
    """LowCmd_ like unirobot / uni_calib send it to the real robot: mode_pr 0, mode_machine of the latest LowState_,
    the given motors enabled (mode 1) with (q, kp, kd, tau), every other motor disabled (mode 0, q = measured, no
    gains / torque), CRC."""
    global _CRC
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.utils.crc import CRC

    if _CRC is None:
        _CRC = CRC()
    m = unitree_hg_msg_dds__LowCmd_()
    m.mode_pr = 0
    m.mode_machine = int(mode_machine)
    for i, mc in enumerate(m.motor_cmd):
        mc.mode, mc.dq, mc.kp, mc.kd, mc.tau = 0, 0.0, 0.0, 0.0, 0.0
        mc.q = float(q_now[i]) if i < len(q_now) else 0.0
    for i, (q, kp, kd, tau) in motors.items():
        mc = m.motor_cmd[i]
        mc.mode, mc.q, mc.dq, mc.kp, mc.kd, mc.tau = 1, float(q), 0.0, float(kp), float(kd), float(tau)
    m.crc = _CRC.Crc(m)
    return m
