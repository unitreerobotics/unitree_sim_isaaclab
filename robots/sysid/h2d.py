# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""H2-D base / lift response.

The H2-D has the same base / lift DDS interface as the G1-D (rt/cmd_vel_no_limit, rt/cmd_hispeed, rt/hispeed_state; only
the odometry topic differs: rt/agv/odom) and its base response has not been identified on the real robot yet, so the
response identified on the real G1-D (robots/sysid/g1d.py) is used as it is. Replace it with an identification of the
H2-D (``identified=True``) when one exists.

The arm / waist joint parameters (``joints`` / ``waist_pitch``) are NOT reused from the G1-D: the H2-D's arms and
waist pitch are different mechanisms, so they keep the modelled values (empty) until the H2-D is identified.
"""

from dataclasses import replace

from robots.sysid.g1d import G1D_SYSID

H2D_SYSID = replace(
    G1D_SYSID,
    robot="H2-D",
    identified=False,  # the values are measured, but on the G1-D
    joints={},  # not the G1-D's arms / waist: the H2-D's own ones are not identified yet
    joints_source="",
    waist_pitch=None,
    source="G1-D base/lift response reused (real G1-D, 2026-11-13, two floors); arm / waist joints not identified on the H2-D",
)
