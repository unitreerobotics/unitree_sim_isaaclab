# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
G1-D robot state observations (independent of the G1 29dof state functions).

Joints are looked up by name (``joint_index.JointGather``), so the functions work for the URDF- or
USD-imported G1-D whatever the joint order is.

DDS: the state is published through the same ``g129`` (rt/lowstate) and ``dex1`` DDS objects as the G1, so
the existing teleoperation clients work unchanged. The observation keeps 29 motor slots; the published
rt/lowstate has 35 (real G1-D layout):

* 12 / 13: waist yaw (torso_Joint) / waist pitch (Yaw_Joint, xr_teleoperate layout)
* 14     : waist pitch again (real flagship slot; also published alone on rt/waistpitchstate)
* 15..28 : arms (same joints as G1, same order)
* 31 / 33: left / right Dex1 gripper motor (Dex1 robot only, wired to the body like on the real robot; the Dex3 hands use the ``dex3`` DDS object; q 0 closed .. 5.4 open)
* 31..34 : Dex2-5 hand motors on a robot with Dex2-5 hands (left fingers, left thumb, right fingers, right thumb; see dex2_5_state.py)
* others  : not present on the G1-D (no legs), read 0. Lift and base go through g1d_mobile_dds.
"""

from __future__ import annotations

import time
from typing import TYPE_CHECKING

import torch

from tasks.common_observations.joint_index import JointGather

# DDS publishers / IMU helper are reused read-only from the G1 modules (they are not robot specific)
from tasks.common_observations.g1_29dof_state import _get_g1_robot_dds_instance, get_robot_imu_data
from tasks.common_observations.gripper_state import _get_gripper_dds_instance
from tasks.common_observations.dex3_state import _get_dex3_dds_instance, get_robot_girl_joint_names
from tasks.common_observations.dex2_5_state import dex2_5_motor_states, has_dex2_5
from robots.unitree_g1d import G1D_DEX1_FINGER_CLOSED, G1D_DEX1_FINGER_OPEN, G1D_WAIST_PITCH_JOINT, G1D_WAIST_YAW_JOINT

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv

ARM_JOINTS = [
    f"{side}_{j}_joint"
    for side in ("left", "right")
    for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")
]
# 29 lowstate motor slots (real G1-D layout, see xr_teleoperate mobile-teleop G1_29_JointWaistIndex):
# 12 = waist yaw, 13 = waist pitch, 15..28 = arms; "" = not present on G1-D (reported as 0)
G1D_LOWSTATE_JOINTS = [""] * 12 + [G1D_WAIST_YAW_JOINT, G1D_WAIST_PITCH_JOINT, ""] + ARM_JOINTS

# Dex1 gripper, DDS order: right, left (one finger joint per gripper is reported)
G1D_DEX1_JOINTS = ["right_dex1_finger_joint_1", "left_dex1_finger_joint_1"]

# The dex1 DDS object converts motor values from/to the G1 Dex1 joint range
# [-0.02 (open), 0.024 (closed)]; map the G1-D finger travel onto that range.
_G1_DEX1_OPEN, _G1_DEX1_CLOSED = -0.02, 0.024


def g1d_finger_to_g1_dex1(x):
    c = (x - G1D_DEX1_FINGER_OPEN) / (G1D_DEX1_FINGER_CLOSED - G1D_DEX1_FINGER_OPEN)
    return _G1_DEX1_OPEN + c * (_G1_DEX1_CLOSED - _G1_DEX1_OPEN)


def g1_dex1_to_g1d_finger(x):
    c = (x - _G1_DEX1_OPEN) / (_G1_DEX1_CLOSED - _G1_DEX1_OPEN)
    return G1D_DEX1_FINGER_OPEN + c * (G1D_DEX1_FINGER_CLOSED - G1D_DEX1_FINGER_OPEN)


# Real G1-D / R1-A7-D: the Dex1 grippers are wired to the body, motors of the lowcmd / lowstate,
# slot 31 = left, 33 = right, motor q in [0 closed, DEX1_MOTOR_OPEN open] (5.4 on the real gripper).
DEX1_LOWCMD_SLOTS = {"left": 31, "right": 33}
DEX1_MOTOR_OPEN = 5.4
LOWSTATE_SLOTS = 35  # unitree_hg LowState_ / LowCmd_ motor array
# Real G1-D flagship waist pitch motor; driven through rt/waistpitchcmd, reported on rt/waistpitchstate
G1D_WAIST_PITCH_SLOT = 14
_DEX1_MOTOR_PER_M = DEX1_MOTOR_OPEN / (G1D_DEX1_FINGER_OPEN - G1D_DEX1_FINGER_CLOSED)


def dex1_motor_to_g1d_finger(q):
    """Dex1 motor q [0 closed, 5.4 open] -> G1-D finger travel [0 closed, 0.041 open] (clamped)."""
    q = min(max(float(q), 0.0), DEX1_MOTOR_OPEN)
    return G1D_DEX1_FINGER_CLOSED + q / _DEX1_MOTOR_PER_M


def dds_lowstate_arrays(env: ManagerBasedRLEnv, pos, vel, torque):
    """35-slot lowstate (env 0) for DDS: the observation slots plus the end effector motors of the real "internal"
    wiring: Dex1 grippers on motors 31 / 33, Dex2-5 hands on 31..34."""
    n = pos.shape[1]
    p, v, t = (torch.zeros(LOWSTATE_SLOTS, device=pos.device, dtype=pos.dtype) for _ in range(3))
    p[:n], v[:n], t[:n] = pos[0], vel[0], torque[0]
    joint_names = set(env.scene["robot"].data.joint_names)
    if has_dex2_5(joint_names):
        slots, q, dq, tau = dex2_5_motor_states(env)
        for i, s in enumerate(slots):
            p[s], v[s], t[s] = q[i], dq[i], tau[i]
        return p, v, t
    if not set(G1D_DEX1_JOINTS) <= joint_names:
        return p, v, t  # Dex3 hands: no gripper motors
    _, fp, fv, ft = _gather_dex1(env, G1D_DEX1_JOINTS, "dex1_lowstate")
    for i, side in enumerate(("right", "left")):  # G1D_DEX1_JOINTS order
        s = DEX1_LOWCMD_SLOTS[side]
        p[s] = (fp[0, i] - G1D_DEX1_FINGER_CLOSED) * _DEX1_MOTOR_PER_M
        v[s] = fv[0, i] * _DEX1_MOTOR_PER_M
        t[s] = ft[0, i]
    return p, v, t


_waist_pitch_dds = []


def _get_waist_pitch_dds():
    """The g1d_waist_pitch DDS object (cached once registered; None before that or without DDS)."""
    if not _waist_pitch_dds:
        try:
            from dds.dds_master import dds_manager

            obj = dds_manager.objects.get("g1d_waist_pitch")
        except Exception:
            obj = None
        if obj is None:
            return None
        _waist_pitch_dds.append(obj)
    return _waist_pitch_dds[0]


_DDS_MIN_INTERVAL_MS = 20


def sim_tick_ms(env) -> int:
    """rt/lowstate tick of the wheeled robots = simulation time [ms] (control steps x step_dt): clients that must follow
    the simulated time (the launcher's arm excitation, the simulator may be slower than real time) read it there."""
    return int(round(int(getattr(env, "common_step_counter", 0)) * float(env.step_dt) * 1000.0))
_state: dict[str, dict] = {}


def _gather_states(env: ManagerBasedRLEnv, names: list[str], tag: str):
    robot = env.scene["robot"]
    joint_pos = robot.data.joint_pos.torch
    st = _state.get(tag)
    if st is None or st["robot"] is not robot:
        st = {"robot": robot, "jg": JointGather(list(robot.data.joint_names), names, joint_pos.device), "dds_last_ms": 0}
        missing = [n for n in st["jg"].missing if n]
        if missing:
            print(f"[g1d_state] {tag}: robot has no joints {missing}; they are reported as 0")
        _state[tag] = st
    jg = st["jg"]
    effort = robot.actuators.applied_effort.torch
    extra = getattr(robot, "_sim_extra_joint_effort", None)  # simulated gravity load of the arms (arm_gravity.py)
    if extra is not None:
        effort = effort - extra.to(effort.device)
    return st, jg.gather(joint_pos), jg.gather(robot.data.joint_vel.torch), jg.gather(effort)


def _gather_dex1(env: ManagerBasedRLEnv, names: list[str], tag: str):
    """As _gather_states for Dex1 grippers given by their first finger joint (``..._finger_joint_1``): position /
    velocity / effort of the gripper = the MEAN of its two finger joints. The Dex1 has one motor that moves both
    fingers; here they are two joints with the same target, and an object that is not centred (or a grip at the force
    limit) pushes one finger back while the other closes further - one finger alone then reports a wrong opening
    (a 71 mm object read as 82 mm = fully open, 2026-11-27). The mean is the motor: opening = 2 x mean travel."""
    st, p1, v1, t1 = _gather_states(env, names, tag)
    partners = [n.replace("finger_joint_1", "finger_joint_2") for n in names]
    if not (set(partners) <= set(env.scene["robot"].data.joint_names)) or partners == list(names):
        return st, p1, v1, t1
    _, p2, v2, t2 = _gather_states(env, partners, tag + "_2")
    return st, 0.5 * (p1 + p2), 0.5 * (v1 + v2), 0.5 * (t1 + t2)


def _dds_due(st) -> bool:
    now_ms = int(time.time() * 1000)
    if now_ms - st["dds_last_ms"] >= _DDS_MIN_INTERVAL_MS:
        st["dds_last_ms"] = now_ms
        return True
    return False


def get_robot_g1d_body_joint_states(env: ManagerBasedRLEnv, enable_dds: bool = True) -> torch.Tensor:
    """[batch, 87] = positions | velocities | torques of the 29 lowstate motor slots."""
    st, pos, vel, torque = _gather_states(env, G1D_LOWSTATE_JOINTS, "g1d_body")
    if enable_dds and pos.shape[0] > 0 and _dds_due(st):
        try:
            dds = _get_g1_robot_dds_instance()
            if dds:
                imu = get_robot_imu_data(env)
                p, v, t = dds_lowstate_arrays(env, pos, vel, torque)
                # waist pitch also on motor 14 and rt/waistpitchstate like the real G1-D flagship (13 kept for
                # clients using the xr_teleoperate G1_29_JointWaistIndex layout)
                p[G1D_WAIST_PITCH_SLOT], v[G1D_WAIST_PITCH_SLOT], t[G1D_WAIST_PITCH_SLOT] = p[13], v[13], t[13]
                dds.write_robot_state(p.cpu().numpy(), v.cpu().numpy(), t.cpu().numpy(), imu[0].cpu().numpy(), tick=sim_tick_ms(env))
                pitch_dds = _get_waist_pitch_dds()
                if pitch_dds:
                    pitch_dds.write_waist_pitch_state(float(p[13]), float(v[13]), float(t[13]))
        except Exception as e:
            print(f"[g1d_state] Error writing robot state to DDS: {e}")
    return torch.cat([pos, vel, torque], dim=1)


def get_robot_g1d_dex1_joint_states(env: ManagerBasedRLEnv, enable_dds: bool = True) -> torch.Tensor:
    """[batch, 2] gripper finger positions (right, left) in the G1-D joint range [0 closed, 0.041 open]."""
    st, pos, vel, torque = _gather_dex1(env, G1D_DEX1_JOINTS, "g1d_dex1")
    if enable_dds and pos.shape[0] > 0 and _dds_due(st):
        try:
            dds = _get_gripper_dds_instance()
            if dds:
                scale = (_G1_DEX1_CLOSED - _G1_DEX1_OPEN) / (G1D_DEX1_FINGER_CLOSED - G1D_DEX1_FINGER_OPEN)
                p = g1d_finger_to_g1_dex1(pos[0]).cpu().numpy()
                v = (vel[0] * scale).cpu().numpy()
                t = torque[0].cpu().numpy()
                dds.write_gripper_state(p[1:], v[1:], t[1:], p[:1], v[:1], t[:1])
        except Exception as e:
            print(f"[g1d_state] Failed to write Dex1 state to DDS: {e}")
    return pos


# Dex3 hands, DDS order (same as the G1 Dex3): left 7 (thumb 0-2, middle 0-1, index 0-1), then right 7
G1D_DEX3_JOINTS = get_robot_girl_joint_names()


def get_robot_g1d_dex3_joint_states(env: ManagerBasedRLEnv, enable_dds: bool = True) -> torch.Tensor:
    """[batch, 14] Dex3 joint positions (left 7, right 7); published on the ``dex3`` DDS object (rt/dex3/*/state)."""
    st, pos, vel, torque = _gather_states(env, G1D_DEX3_JOINTS, "g1d_dex3")
    if enable_dds and pos.shape[0] > 0 and _dds_due(st):
        try:
            dds = _get_dex3_dds_instance()
            if dds:
                p, v, t = (x[0].contiguous().cpu().numpy() for x in (pos, vel, torque))
                dds.write_hand_states(p[:7], v[:7], t[:7], p[7:], v[7:], t[7:])
        except Exception as e:
            print(f"[g1d_state] Failed to write Dex3 state to DDS: {e}")
    return pos
