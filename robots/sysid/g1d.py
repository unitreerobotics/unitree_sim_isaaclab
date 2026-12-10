# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""G1-D base / lift response, identified on the real robot.

Arm / waist joints identified with the Unitree Sim Launcher's arm excitation (launcher/arm_fit.py) on 2026-12-08 10:41 from recording
20261208_103221_g1d_arm-excite (DDS domain 0 real robot, enp3s0).
The base / lift values are unchanged.

Previous notes:
    G1-D base / lift response, identified on the real robot.

    Arm / waist joints identified with the Unitree Sim Launcher's arm excitation (launcher/arm_fit.py) on 2026-12-08 10:41 from recording
    20261208_103221_g1d_arm-excite (DDS domain 0 real robot, enp3s0).
    The base / lift values are unchanged.

    Previous notes:
        G1-D base / lift response, identified on the real robot.

        Arm / waist joints identified with the Unitree Sim Launcher's arm excitation (launcher/arm_fit.py) on 2026-11-23 11:18 from recording
        20261123_111004_g1d_arm-excite (DDS domain 0 real robot, wlo1).
        The base / lift values are unchanged.

        Previous notes:
            G1-D base / lift response, identified on the real robot.

            Data: 2026-11-13, remote-controlled drives (all four speed gears, 0 .. 1.0 m/s, turns, stops, reversing) on two floors,
            lift up / down. Inputs rt/cmd_vel_no_limit / rt/cmd_hispeed; true velocity from the body IMU (yaw rate) and the
            odometry fused with the IMU forward acceleration (forward velocity); odometry rt/slamware_ros_sdk_server_node/odom.

            Fit quality (held-out recordings, vs true velocity): forward median |e| 0.009 m/s, yaw rate median |e| 0.002 rad/s.
            Floor dependent: forward decel 1.05 (floor B) .. 1.33 (floor A) m/s^2 - 1.2 used. Not modelled: rarely (~1 in 20
            accelerations, when the command dropped to 0 for a moment) the real base accelerated at 1 .. 1.6 m/s^2.
            Forward gain: 1.05 .. 1.07 relative to the slamware odometry scale (no external reference) - 1.0 used.

            Waist pitch (2026-11-23): remote-controlled pitch moves 0 .. 2.35 rad with stops, read-only (rt/waistpitchstate
            tau_est vs the URDF gravity torque of the upper body, 24k samples). The motor carries the weight (a 65 s hold at
            1.76 rad: -54.7 N m measured, -53.7 N m model). The transmission has a load dependent friction: while moving
            tau_est - gravity = +/- (14.2 + 0.278 |gravity|) + 4.3 N m (rms residual 3.3 N m, ~0.2 rad/s, viscous negligible);
            stopped, the torque stays inside that band (stopped after bending forward +11 + 0.25 |g|, after raising -7 - 0.25 |g|).
            Without motor torque it holds by friction alone only below ~12 N m of gravity (pitch < ~0.25 rad).
"""

from robots.sysid import AxisResponse, JointSysID, MobileBaseSysID, WaistPitchSysID, selected

G1D_SYSID = MobileBaseSysID(
    robot="G1-D",
    identified=True,
    linear=AxisResponse(delay=0.14, gain=1.0, accel=0.35, decel=1.2, tau=0.02),
    angular=AxisResponse(delay=0.1, gain=0.97, accel=1.8, decel=4.0, tau=0.02),
    lift=AxisResponse(delay=0.0, gain=1.0, accel=None, decel=None, tau=0.0),
    lift_max_speed=0.077,  # [m/s] at a full (normalised) lift command
    cmd_timeout=0.3,
    odom_latency=0.105,  # [s] published base state lags the motion
    state_rate=20.0,  # [Hz] base state topics
    source="real G1-D, 2026-11-13, two floors",
    # arm / waist joints: what the real joint has on top of the simulated one (delay [s], armature [kg m^2],
    # viscous [N m s/rad], coulomb [N m], bias [N m], gravity_scale), launcher/arm_fit.py
    joints={
        "left_shoulder_pitch_joint": JointSysID(delay=0.0, armature=0.0369, viscous=0.0, coulomb=0.7566, static=0.6932, bias=0.8964, gravity_scale=0.2506),
        "right_shoulder_pitch_joint": JointSysID(delay=0.0, armature=0.0334, viscous=0.0, coulomb=0.8802, static=0.9199, bias=0.7834, gravity_scale=0.2685),
        "left_shoulder_roll_joint": JointSysID(delay=0.0, armature=0.0203, viscous=0.0, coulomb=0.5209, static=0.4864, bias=0.1249, gravity_scale=0.1254),
        "right_shoulder_roll_joint": JointSysID(delay=0.0, armature=0.0313, viscous=0.0, coulomb=0.5783, static=0.4479, bias=0.4489, gravity_scale=0.3557),
        "left_shoulder_yaw_joint": JointSysID(delay=0.0, armature=0.0098, viscous=0.0, coulomb=0.319, static=0.3135, bias=0.0126, gravity_scale=0.0),
        "right_shoulder_yaw_joint": JointSysID(delay=0.0, armature=0.0086, viscous=0.0, coulomb=0.3259, static=0.2831, bias=-0.2137, gravity_scale=0.0),
        "left_elbow_joint": JointSysID(delay=0.0, armature=0.0035, viscous=0.0, coulomb=0.5962, static=0.6642, bias=-0.2408, gravity_scale=0.0),
        "right_elbow_joint": JointSysID(delay=0.0, armature=0.0022, viscous=0.0, coulomb=0.6041, static=0.6064, bias=-0.4023, gravity_scale=0.0),
        "left_wrist_roll_joint": JointSysID(delay=0.0, armature=0.0105, viscous=0.0, coulomb=0.2131, static=0.1875, bias=0.0485, gravity_scale=0.0),
        "right_wrist_roll_joint": JointSysID(delay=0.0, armature=0.0137, viscous=0.0, coulomb=0.2639, static=0.0639, bias=0.1302, gravity_scale=0.0),
        "left_wrist_pitch_joint": JointSysID(delay=0.0, armature=0.0004, viscous=0.0, coulomb=0.363, static=0.3415, bias=0.0143, gravity_scale=0.0),
        "right_wrist_pitch_joint": JointSysID(delay=0.0, armature=0.0006, viscous=0.0, coulomb=0.3235, static=0.3445, bias=-0.0179, gravity_scale=0.0),
        "left_wrist_yaw_joint": JointSysID(delay=0.0, armature=0.0021, viscous=0.0, coulomb=0.1571, static=0.0945, bias=0.0301, gravity_scale=0.0),
        "right_wrist_yaw_joint": JointSysID(delay=0.0, armature=0.0017, viscous=0.0, coulomb=0.1785, static=0.117, bias=-0.036, gravity_scale=0.0),
        "torso_Joint": JointSysID(delay=0.0, armature=0.6, viscous=2.632, coulomb=1.497, static=1.497, bias=0.0, gravity_scale=0.0),
    },
    joints_source="recording 20261208_103221_g1d_arm-excite (torso_Joint: sim_api RMS refit — armature 0.6 = rotor inertia + harmonic-drive compliance, replaces the old coulomb 2.92 deadband)",
    waist_pitch=WaistPitchSysID(coulomb=14.2, coulomb_load=0.278, viscous=0.0, bias=3.0,
                                source="real G1-D, 2026-11-23, remote-controlled waist pitch moves, read-only"),
)
G1D_SYSID = selected(G1D_SYSID)  # UNITREE_SIM_ALIGN=0: ideal response (robots/sysid/__init__.py)
