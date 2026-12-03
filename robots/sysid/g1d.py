# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""G1-D base / lift response, identified on the real robot.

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
        "left_shoulder_pitch_joint": JointSysID(delay=0.002, armature=0.0356, viscous=0.0, coulomb=0.7672, static=0.7238, bias=0.555, gravity_scale=0.1952),
        "right_shoulder_pitch_joint": JointSysID(delay=0.0025, armature=0.0338, viscous=0.0, coulomb=0.8789, static=0.9418, bias=0.4595, gravity_scale=0.2314),
        "left_shoulder_roll_joint": JointSysID(delay=0.0045, armature=0.0011, viscous=0.0, coulomb=0.4499, static=0.4458, bias=0.0796, gravity_scale=0.1112),
        "right_shoulder_roll_joint": JointSysID(delay=0.0045, armature=0.0106, viscous=0.0, coulomb=0.5381, static=0.4327, bias=0.2982, gravity_scale=0.2803),
        "left_shoulder_yaw_joint": JointSysID(delay=0.0005, armature=0.0053, viscous=0.0, coulomb=0.2981, static=0.3512, bias=-0.0137, gravity_scale=0.0),
        "right_shoulder_yaw_joint": JointSysID(delay=0.0, armature=0.0086, viscous=0.0, coulomb=0.3164, static=0.3165, bias=-0.2267, gravity_scale=0.0),
        "left_elbow_joint": JointSysID(delay=0.0, armature=0.0048, viscous=0.0, coulomb=0.6101, static=0.6836, bias=-0.2707, gravity_scale=0.0),
        "right_elbow_joint": JointSysID(delay=0.0, armature=0.0026, viscous=0.0, coulomb=0.6077, static=0.5518, bias=-0.4369, gravity_scale=0.0),
        "left_wrist_roll_joint": JointSysID(delay=0.0, armature=0.0121, viscous=0.0, coulomb=0.2477, static=0.1963, bias=0.0545, gravity_scale=0.0),
        "right_wrist_roll_joint": JointSysID(delay=0.0, armature=0.0134, viscous=0.0, coulomb=0.2451, static=0.1285, bias=0.1344, gravity_scale=0.0),
        "left_wrist_pitch_joint": JointSysID(delay=0.0, armature=0.0055, viscous=0.0019, coulomb=0.3811, static=0.3945, bias=0.0016, gravity_scale=0.0),
        "right_wrist_pitch_joint": JointSysID(delay=0.0, armature=0.0052, viscous=0.0, coulomb=0.3219, static=0.339, bias=-0.0048, gravity_scale=0.0),
        "left_wrist_yaw_joint": JointSysID(delay=0.0, armature=0.0036, viscous=0.0663, coulomb=0.2045, static=0.091, bias=0.0438, gravity_scale=0.0),
        "right_wrist_yaw_joint": JointSysID(delay=0.0, armature=0.0052, viscous=0.1309, coulomb=0.2198, static=0.1268, bias=-0.0543, gravity_scale=0.0),
    },
    joints_source="launcher arm excitation 2026-11-23 11:18, recording 20261123_111004_g1d_arm-excite",
    waist_pitch=WaistPitchSysID(coulomb=14.2, coulomb_load=0.278, viscous=0.0, bias=3.0,
                                source="real G1-D, 2026-11-23, remote-controlled waist pitch moves, read-only"),
)

G1D_SYSID = selected(G1D_SYSID)  # UNITREE_SIM_ALIGN=0: ideal response (robots/sysid/__init__.py)
