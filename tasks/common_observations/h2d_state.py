# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
H2-D robot state observations.

Joints are looked up by name, the state is published through the same ``g129`` (rt/lowstate) and ``dex1`` DDS objects
as the G1 / G1-D. lowstate motor slots (35, like the real H2-D):

* 14      : waist pitch (logical slot of the observation only: like on the real robot it is NOT in rt/lowstate but on
            rt/waistpitchstate, which uses the DDS sign of the real waist interface: flexion positive = -joint position)
* 15..28  : arms (same joint names / order as the G1)
* 29 / 30 : head pitch (positive = head down) / head yaw
* others  : not present on the H2-D (read 0). Lift and base go through h2d_mobile_dds.py. The Dex1 grippers are wired
            externally (rt/dex1/{left,right}/state, ``dex1`` DDS object), not on the body lowstate.

The joint positions of the other joints are the DDS values 1:1 (the URDF follows the real-robot joint conventions).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from robots.unitree_h2d import (
    H2D_DEX1_FINGER_CLOSED,
    H2D_DEX1_FINGER_OPEN,
    H2D_HEAD_PITCH_JOINT,
    H2D_HEAD_YAW_JOINT,
    H2D_WAIST_PITCH_JOINT,
    H2D_WAIST_PITCH_SIGN,
)
from tasks.common_observations.g1_29dof_state import _get_g1_robot_dds_instance, get_robot_imu_data
from tasks.common_observations.g1d_state import (
    ARM_JOINTS,
    LOWSTATE_SLOTS,
    _dds_due,
    sim_tick_ms,
    _gather_dex1,
    _gather_states,
    _get_waist_pitch_dds,
)
from tasks.common_observations.gripper_state import _get_gripper_dds_instance

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv

WAIST_PITCH_SLOT = 14
H2D_LOWSTATE_JOINTS = [""] * WAIST_PITCH_SLOT + [H2D_WAIST_PITCH_JOINT] + ARM_JOINTS + [H2D_HEAD_PITCH_JOINT, H2D_HEAD_YAW_JOINT]

# Dex1 gripper, DDS order: right, left (one finger joint per gripper is reported)
H2D_DEX1_JOINTS = ["right_dex1_finger_joint_1", "left_dex1_finger_joint_1"]

# The dex1 DDS object converts motor values from/to the G1 Dex1 joint range [-0.02 (open), 0.024 (closed)]; map the
# H2-D finger travel [0.0245 open, -0.02 closed] onto that range.
_G1_DEX1_OPEN, _G1_DEX1_CLOSED = -0.02, 0.024


def h2d_finger_to_g1_dex1(x):
    c = (x - H2D_DEX1_FINGER_OPEN) / (H2D_DEX1_FINGER_CLOSED - H2D_DEX1_FINGER_OPEN)
    return _G1_DEX1_OPEN + c * (_G1_DEX1_CLOSED - _G1_DEX1_OPEN)


def g1_dex1_to_h2d_finger(x):
    c = (x - _G1_DEX1_OPEN) / (_G1_DEX1_CLOSED - _G1_DEX1_OPEN)
    return H2D_DEX1_FINGER_OPEN + c * (H2D_DEX1_FINGER_CLOSED - H2D_DEX1_FINGER_OPEN)


# Dex1 motor q [0 closed, 5.4 open] -> H2-D finger travel (clamped); only used for a Dex1 wired to the body lowcmd
DEX1_MOTOR_OPEN = 5.4


def dex1_motor_to_h2d_finger(q):
    q = min(max(float(q), 0.0), DEX1_MOTOR_OPEN)
    return H2D_DEX1_FINGER_CLOSED + q / DEX1_MOTOR_OPEN * (H2D_DEX1_FINGER_OPEN - H2D_DEX1_FINGER_CLOSED)


def get_robot_h2d_body_joint_states(env: ManagerBasedRLEnv, enable_dds: bool = True) -> torch.Tensor:
    """[batch, 93] = positions | velocities | torques of lowstate motor slots 0..30 (waist pitch in the DDS sign)."""
    st, pos, vel, torque = _gather_states(env, H2D_LOWSTATE_JOINTS, "h2d_body")
    for x in (pos, vel, torque):
        x[:, WAIST_PITCH_SLOT] *= H2D_WAIST_PITCH_SIGN
    if enable_dds and pos.shape[0] > 0 and _dds_due(st):
        try:
            dds = _get_g1_robot_dds_instance()
            if dds:
                n = pos.shape[1]
                p, v, t = (torch.zeros(LOWSTATE_SLOTS, device=pos.device, dtype=pos.dtype) for _ in range(3))
                p[:n], v[:n], t[:n] = pos[0], vel[0], torque[0]
                pitch = (float(p[WAIST_PITCH_SLOT]), float(v[WAIST_PITCH_SLOT]), float(t[WAIST_PITCH_SLOT]))
                p[WAIST_PITCH_SLOT] = v[WAIST_PITCH_SLOT] = t[WAIST_PITCH_SLOT] = 0.0  # not in the real rt/lowstate
                imu = get_robot_imu_data(env)
                dds.write_robot_state(p.cpu().numpy(), v.cpu().numpy(), t.cpu().numpy(), imu[0].cpu().numpy(), tick=sim_tick_ms(env))
                pitch_dds = _get_waist_pitch_dds()
                if pitch_dds:
                    pitch_dds.write_waist_pitch_state(*pitch)
        except Exception as e:
            print(f"[h2d_state] Error writing robot state to DDS: {e}")
    return torch.cat([pos, vel, torque], dim=1)


def get_robot_h2d_dex1_joint_states(env: ManagerBasedRLEnv, enable_dds: bool = True) -> torch.Tensor:
    """[batch, 2] gripper finger positions (right, left) in the H2-D joint range [-0.02 closed, 0.0245 open]."""
    st, pos, vel, torque = _gather_dex1(env, H2D_DEX1_JOINTS, "h2d_dex1")
    if enable_dds and pos.shape[0] > 0 and _dds_due(st):
        try:
            dds = _get_gripper_dds_instance()
            if dds:
                scale = (_G1_DEX1_CLOSED - _G1_DEX1_OPEN) / (H2D_DEX1_FINGER_CLOSED - H2D_DEX1_FINGER_OPEN)
                p = h2d_finger_to_g1_dex1(pos[0]).cpu().numpy()
                v = (vel[0] * scale).cpu().numpy()
                t = torque[0].cpu().numpy()
                dds.write_gripper_state(p[1:], v[1:], t[1:], p[:1], v[:1], t[:1])
        except Exception as e:
            print(f"[h2d_state] Failed to write Dex1 state to DDS: {e}")
    return pos
