# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
DDS bridge for the Unitree H2-D mobile base and lift (same topics / messages as the real robot, see unirobot
``unitree_sdk2.base_lift``): the G1-D interface, with the odometry on ``rt/agv/odom``.

Subscribed:
    rt/cmd_hispeed         geometry_msgs/Point32   z = lift speed command in [-1, 1] (0 = hold)
    rt/cmd_vel_no_limit    geometry_msgs/Twist     linear.x [m/s], angular.z [rad/s]
Published:
    rt/hispeed_state       geometry_msgs/Point32   y = lift height [m] (0 .. 0.45), z = lift speed normalised to [-1, 1]
    rt/agv/odom            nav_msgs/Odometry       base pose (odom frame) and twist
"""

from dds.g1d_mobile_dds import G1DMobileDDS

TOPIC_MOVE_STATE = "rt/agv/odom"


class H2DMobileDDS(G1DMobileDDS):
    ROBOT = "H2-D"
    MOVE_STATE_TOPIC = TOPIC_MOVE_STATE
    SHM_PREFIX = "isaac_h2d_mobile"

    def __init__(self, node_name: str = "h2d_mobile"):
        super().__init__(node_name)

    def lift_max_speed(self) -> float:
        from robots.sysid.h2d import H2D_SYSID

        return H2D_SYSID.lift_max_speed
