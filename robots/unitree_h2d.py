# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Configuration for the Unitree H2-D (wheeled base + lift + waist pitch + head + two 7-DoF arms) with Dex1-1 grippers.

Asset: assets/urdf/h2d_description/h2d.urdf, loaded through ``robots/robot_assets.py``. Its joint model is the one of the
hardware-validated H2-D URDF of the real-robot control stack (unirobot): the joint positions of rt/lowcmd / rt/lowstate
are the joint positions of the model 1:1, except the waist pitch (see below).

Joints (lowcmd / lowstate motor index):
    left_wheel_roll_joint, right_wheel_roll_joint : drive wheels (free; the held base hovers)
    waist_heave_joint      : lift, prismatic, -0.45 (lowest) .. 0 (highest) m; the lift HEIGHT of rt/hispeed_state /
                             rt/cmd_hispeed is 0 .. 0.45 m above the lowest position (q = height - 0.45)
    waist_pitch_joint      : waist pitch, axis -Y, -2 .. 0 rad. NOT on rt/lowcmd: rt/waistpitchcmd / rt/waistpitchstate
                             (unitree_hg MotorCmd_ / MotorState_), with the sign of the real move_service: flexion
                             (bending forward) positive, i.e. DDS q = -joint position. Logical lowcmd slot 14.
    <side>_{shoulder_*,elbow,wrist_*}_joint : 7-dof arms, motors 15..28
    head_pitch_joint, head_yaw_joint        : head, motors 29 / 30. head_pitch_joint has axis +Y here (positive = head
                                              down, like the real motor 29 reading: verified by the uni_calib eye-to-hand
                                              calibration); unirobot's URDF has -Y with the same limits
    <side>_dex1_finger_joint_1/2            : Dex1-1 fingers, prismatic, -0.02 (closed) .. 0.0245 (open) m; wired
                                              externally (rt/dex1/{left,right}/cmd / state)

The base is a floating base held / driven by the action provider (action_provider/action_provider_h2d_dds.py), like the G1-D.
"""

import os

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

from robots.robot_assets import robot_spawn_cfg
from robots.sysid.h2d import H2D_SYSID  # noqa: F401  (re-exported)

project_root = os.environ.get("PROJECT_ROOT") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

H2D_ASSET_DIR = f"{project_root}/assets/urdf/h2d_description"
H2D_DEX1_ASSET = f"{H2D_ASSET_DIR}/h2d.urdf"

# Dex1-1 fingers (both fingers of a gripper take the same value)
H2D_DEX1_FINGER_OPEN = 0.0245
H2D_DEX1_FINGER_CLOSED = -0.02

# lift / waist / head
H2D_LIFT_JOINT = "waist_heave_joint"
H2D_LIFT_TRAVEL = 0.45  # [m] lift height range 0 .. 0.45 m; joint position = height - 0.45
H2D_LIFT_ZERO = -H2D_LIFT_TRAVEL  # joint position at lift height 0
# default lift height: the shoulders are then at ~1.09 m above the floor, like those of the G1-D at lift 0 (shoulder joint
# at 1.307 m above the base frame at the highest position)
H2D_LIFT_DEFAULT = 0.15  # [m] height
H2D_WAIST_PITCH_JOINT = "waist_pitch_joint"
H2D_WAIST_PITCH_SIGN = -1.0  # DDS q (flexion positive) = sign * joint position
# the real waist pitch moves with the profile of the H2-D waist interface (move_service): 20000 * 2 pi / 524288 rad/s
H2D_WAIST_PITCH_MAX_SPEED = 20000.0 * 2.0 * 3.141592653589793 / 524288.0
H2D_HEAD_PITCH_JOINT = "head_pitch_joint"  # lowcmd/lowstate motor 29
H2D_HEAD_YAW_JOINT = "head_yaw_joint"  # lowcmd/lowstate motor 30
H2D_WHEEL_RADIUS = 0.0825
H2D_WHEEL_SEPARATION = 2 * 0.246
# base_link origin above the floor: the lowest part of the chassis (casters) is 0.0861 m below it, the drive wheels 0.0825 m
H2D_BASE_HEIGHT = 0.0861

H2D_ARM_JOINT_POS = {
    f"{side}_{j}_joint": 0.0
    for side in ("left", "right")
    for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")
}


def _h2d_cfg(asset: str, hand_joint_pos: dict, hand_actuators: dict) -> ArticulationCfg:
    """H2-D articulation with the given asset; ``hand_*`` = default pose / actuators of its end effectors."""
    return ArticulationCfg(
        spawn=robot_spawn_cfg(
            asset,
            fix_base=False,  # floating base, held / moved by the action provider
            activate_contact_sensors=True,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                # no physical gravity on the robot: its base is carried kinematically (velocity written every control
                # step), which cancels gravity on the joints only partly (the wheels / casters touch the floor now and
                # then); the action provider applies the arm / waist gravity load exactly instead
                # (action_provider/arm_gravity.py), so the arm joints feel the URDF model's gravity
                disable_gravity=True,
                retain_accelerations=True,
                linear_damping=0.0,
                angular_damping=0.0,
                max_linear_velocity=1000.0,
                max_angular_velocity=1000.0,
                max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=4,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, H2D_BASE_HEIGHT),
            joint_pos={
                ".*_wheel_roll_joint": 0.0,
                H2D_LIFT_JOINT: H2D_LIFT_DEFAULT + H2D_LIFT_ZERO,
                H2D_WAIST_PITCH_JOINT: 0.0,
                H2D_HEAD_PITCH_JOINT: 0.0,
                H2D_HEAD_YAW_JOINT: 0.0,
                **H2D_ARM_JOINT_POS,
                **hand_joint_pos,
            },
            joint_vel={".*": 0.0},
        ),
        # 1.0: several defaults (waist pitch, fingers) lie at a joint limit
        soft_joint_pos_limit_factor=1.0,
        actuators={
            "wheels": ImplicitActuatorCfg(joint_names_expr=[".*_wheel_roll_joint"], stiffness=0.0, damping=1.0),
            "lift": ImplicitActuatorCfg(
                # ~45 kg above the lift; bounds the force when pressing onto obstacles
                # no solver velocity limit: the URDF 0.2 m/s limit together with the stiff drive can make PhysX diverge;
                # the lift speed is limited by the action provider (robots/sysid/h2d.py)
                joint_names_expr=[H2D_LIFT_JOINT], joint_effort_limit=1500.0, joint_velocity_limit=1.0, stiffness=1.0e5, damping=1.0e3
            ),
            "waist": ImplicitActuatorCfg(
                joint_names_expr=[H2D_WAIST_PITCH_JOINT], joint_effort_limit=1000.0, joint_velocity_limit=5.0, stiffness=1.0e4, damping=1.0e3
            ),
            "head": ImplicitActuatorCfg(joint_names_expr=[H2D_HEAD_PITCH_JOINT, H2D_HEAD_YAW_JOINT], stiffness=100.0, damping=5.0),
            "arms": ImplicitActuatorCfg(
                joint_names_expr=[".*_shoulder_.*_joint", ".*_elbow_joint", ".*_wrist_.*_joint"],
                stiffness={".*_shoulder_.*_joint": 300.0, ".*_elbow_joint": 300.0, ".*_wrist_.*_joint": 100.0},
                damping={".*_shoulder_.*_joint": 3.0, ".*_elbow_joint": 3.0, ".*_wrist_.*_joint": 2.0},
            ),
            **hand_actuators,
        },
    )


H2D_CFG_WITH_DEX1 = _h2d_cfg(
    H2D_DEX1_ASSET,
    {".*_dex1_finger_joint_.*": H2D_DEX1_FINGER_OPEN},
    # armature: the finger links are light (87 g); keeps contacts pressed by the arm / lift (e.g. hands on the table)
    # from blowing up the solver
    {"grippers": ImplicitActuatorCfg(joint_names_expr=[".*_dex1_finger_joint_.*"], stiffness=800.0, damping=10.0, armature=0.05)},
)
