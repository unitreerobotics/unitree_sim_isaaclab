# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""R1-A7-D base / column response, identified on the real robot.

Data: R1-D, remote-controlled drives (all three speed gears, straight, turning in place, column up / down; 37
recordings), body IMU rt/secondary_imu (gyro in 0.1 deg/s, calibrated against the IMU heading), rt/state_vel,
column motor speed. The physical remote does not go through rt/cmd_vel; the command was the remote stick from
rt/lowstate (time-corrected with its board tick).

* Speed gears: full stick 0.55 / 1.0 / 1.5 m/s. The acceleration is the same in every gear (the controller's
  rt/state_vel ramps 0.57 / 0.30 / 0.20 per s), which fixes the ratio of the gears; the absolute value from the IMU
  is +-10 % (body pitch while accelerating): 0.60 / 1.11 / 1.45 m/s.
* Turning: 1.2 rad/s at full stick in every gear; the real base speeds up turning right much more slowly than
  turning left (IMU: 2.7 vs 1.2 rad/s^2; the commanded rt/state_vel ramp is symmetric).
* Not measured: the delay from rt/cmd_vel to the motion (the remote is read by the base controller before it
  appears in rt/lowstate) - 0.05 s assumed; the command timeout (nominal 600 ms). Floor: not separated (the decel
  is an average over the floors driven on).
* Not modelled: turning while driving - both accelerations are lower than alone, and at ~0.9 m/s the yaw rate was
  up to ~20 % above the command (few recordings).
"""

from robots.sysid import AxisResponse, MobileBaseSysID, selected

R1A7D_GEAR_VMAX = {"low": 0.55, "mid": 1.0, "high": 1.5}  # [m/s] full stick / |rt/cmd_vel.linear.x| = 1
R1A7D_MAX_ANGULAR_VEL = 1.2  # [rad/s] at |rt/cmd_vel.angular.z| = 1 (all gears; measured 1.18 .. 1.20)

R1A7D_SYSID = MobileBaseSysID(
    robot="R1-A7-D",
    identified=True,
    linear=AxisResponse(delay=0.05, accel=0.30, decel=1.5, decel_neg=1.2, tau=0.04),  # [s], [m/s^2]
    angular=AxisResponse(delay=0.05, accel=3.3, accel_neg=1.4, decel=4.1, tau=0.03),  # left +, [rad/s^2]
    lift=AxisResponse(delay=0.02, accel=0.135, decel=0.24, tau=0.02),  # [m/s^2]
    lift_max_speed=0.077,  # [m/s] at |rt/cmd_vel.linear.z| = 1 (3 recordings, up and down)
    cmd_timeout=0.6,  # nominal (not measured)
    odom_latency=0.0,  # rt/state_vel is the controller's rate-limited command, ~15 ms ahead of the motion
    state_rate=50.0,  # rt/state_vel, rt/height_state, rt/height_alarm
    source="real R1-D, remote drives in all 3 gears + IMU; rt/cmd_vel delay assumed",
)

R1A7D_SYSID = selected(R1A7D_SYSID)  # UNITREE_SIM_ALIGN=0: ideal response (robots/sysid/__init__.py)
