# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""DDS action provider for the Unitree H2-D (wheeled base + lift + waist pitch + head + two 7-DoF arms, Dex1-1 grippers).

Same structure as the G1-D provider, with the H2-D interface of the real robot (unirobot ``body.h2_d_flagship`` /
``base_group.h2_d_base`` / external Dex1-1):

* rt/lowcmd: motors 15..28 -> arms, 29 / 30 -> head pitch / yaw. The joint positions are the joint positions of the model
  1:1 (h2d.urdf follows the real-robot joint conventions).
* Waist pitch: only rt/waistpitchcmd (unitree_hg MotorCmd_, q = flexion, positive = bending forward = -joint position);
  logical lowcmd slot 14 is not on the real rt/lowcmd. Like the real waist (move_service profile position) it moves at
  most 20000 * 2 pi / 524288 rad/s (~0.24 rad/s).
* Dex1-1 grippers, wired externally: rt/dex1/{left,right}/cmd (``dex1``, --enable_dex1_dds), the G1 Dex1 joint range
  [-0.02 open, 0.024 closed] is mapped to the finger travel [0.0245 open, -0.02 closed] of both fingers.
* rt/cmd_hispeed (``h2d_mobile``): lift speed command z in [-1, 1] -> lift HEIGHT target 0 .. 0.45 m (joint position
  = height - 0.45).
* rt/cmd_vel_no_limit (``h2d_mobile``): linear.x / angular.z drive the base through the response of ``SYSID``
  (robots/sysid/h2d.py: the response identified on the real G1-D is used). Published back: rt/hispeed_state (lift
  height / speed) and rt/agv/odom (odometry).
"""

from action_provider.action_provider_g1d_dds import G1DDDSActionProvider
from robots.sysid.h2d import H2D_SYSID
from robots.unitree_h2d import (
    H2D_HEAD_PITCH_JOINT,
    H2D_HEAD_YAW_JOINT,
    H2D_LIFT_JOINT,
    H2D_LIFT_TRAVEL,
    H2D_LIFT_ZERO,
    H2D_WAIST_PITCH_JOINT,
    H2D_WAIST_PITCH_MAX_SPEED,
    H2D_WAIST_PITCH_SIGN,
)
from tasks.common_observations.h2d_state import g1_dex1_to_h2d_finger, dex1_motor_to_h2d_finger


class H2DDDSActionProvider(G1DDDSActionProvider):
    ROBOT = "H2-D"
    LOWCMD_EXTRA = {H2D_HEAD_PITCH_JOINT: 29, H2D_HEAD_YAW_JOINT: 30}
    PD_EXTRA = {}  # no waist yaw (the waist pitch has its own topic)
    LOWCMD_GATED = {}
    WAIST_PITCH_DDS = "g1d_waist_pitch"  # rt/waistpitchcmd / rt/waistpitchstate, same topics / messages as the G1-D flagship
    WAIST_PITCH_JOINT = H2D_WAIST_PITCH_JOINT
    WAIST_PITCH_SIGN = H2D_WAIST_PITCH_SIGN
    WAIST_PITCH_MAX_SPEED = H2D_WAIST_PITCH_MAX_SPEED
    WAIST_PITCH_PD = False  # the real H2-D waist pitch follows a q-only position profile (unirobot: mode 0), not a PD motor
    LIFT_JOINTS = (H2D_LIFT_JOINT,)
    LIFT_STAGE_MAX = H2D_LIFT_TRAVEL
    LIFT_ZERO = H2D_LIFT_ZERO
    MOBILE_DDS = "h2d_mobile"  # rt/cmd_vel_no_limit, rt/cmd_hispeed -> rt/agv/odom, rt/hispeed_state
    SYSID = H2D_SYSID
    DEX1_LOWCMD_SLOTS = {}  # the Dex1-1 grippers are wired externally (rt/dex1/*), not to the body lowcmd
    FINGER_FROM_G1_DEX1 = staticmethod(g1_dex1_to_h2d_finger)
    FINGER_FROM_MOTOR = staticmethod(dex1_motor_to_h2d_finger)
