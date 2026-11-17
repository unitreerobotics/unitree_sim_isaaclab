# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
Camera presets for the Unitree H2-D (independent of the G1 / G1-D presets).

* head stereo: attached to ``head_left_eye_link`` / ``head_right_eye_link`` of the H2-D URDF (children of ``head_yaw_link``,
  x forward, +-3 cm to the sides: the 60 mm baseline of the real head stereo camera), looking straight forward (the
  head_pitch / head_yaw joints tilt it). Intrinsics: calibration head_left / head_right if usable.
* wrist: on top of the Dex1 gripper, looking 30 deg down at the fingers. The Dex1-1 gripper of the H2-D has the geometry of
  the one of the G1-D, so the mount is the G1-D one (``<side>_dex1_camera_link`` of g1_d_with_dex1_1.urdf: a fixed joint of
  the gripper base link; optical axis = link +x, image up = link +y, lens 2.4 mm in front of the link origin), expressed
  in the ``<side>_dex1_base_link`` of the H2-D URDF. The real H2-D wrist cameras (USB UVC) are not calibrated here.
  Intrinsics: left_wrist / right_wrist if usable.
"""

from __future__ import annotations

from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass

from robots.robot_assets import robot_link_prim_path
from robots.unitree_h2d import H2D_DEX1_ASSET

from .camera_calibration import compose_pose, rotmat_to_quat_xyzw, rpy_to_quat_xyzw
from .camera_configs import CameraBaseCfg

H2D_HEAD_LEFT_EYE_LINK = "head_left_eye_link"
H2D_HEAD_RIGHT_EYE_LINK = "head_right_eye_link"
# ROS camera frame (x right, y down, z forward) in a link frame with x forward / z up
_ROS_CAM_IN_XFWD_LINK = (-0.5, 0.5, -0.5, 0.5)
# G1-D / H2-D Dex1-1: camera link in the gripper base link (fixed joint of g1_d_with_dex1_1.urdf)
_DEX1_CAMERA_LINK_POS = (0.068743, 0.0, 0.047476)
_DEX1_CAMERA_LINK_QUAT = rpy_to_quat_xyzw(1.5708, 0.5236, 0.0)
# ROS camera in the camera link: z (forward) = link x, y (down) = -link y, x (right) = link z
_ROS_CAM_IN_DEX1_CAMERA_LINK = rotmat_to_quat_xyzw([[0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]])
_DEX1_CAMERA_LENS_OFFSET = (0.0024, 0.0, 0.0)
# the gripper fingers are only ~9 cm in front of the wrist camera: near plane 1 cm (default 0.1 m clips them)
_WRIST_CLIPPING_RANGE = (0.01, 1.0e5)
_ROBOT_PRIM = "/World/envs/env_.*/Robot"


def _link_path(link: str) -> str:
    return f"{_ROBOT_PRIM}/{robot_link_prim_path(H2D_DEX1_ASSET, link)}"


@configclass
class H2DCameraPresets:
    """Cameras of the H2-D."""

    @classmethod
    def head_left_camera(cls) -> CameraCfg:
        """head stereo left eye (scene key ``front_camera`` -> image ``head``)."""
        return CameraBaseCfg.get_camera_config(
            prim_path=f"{_link_path(H2D_HEAD_LEFT_EYE_LINK)}/front_cam", pos_offset=(0.0, 0.0, 0.0), rot_offset=_ROS_CAM_IN_XFWD_LINK,
            calib_name="head_left",
        )

    @classmethod
    def head_right_camera(cls) -> CameraCfg:
        """head stereo right eye (scene key ``front_right_camera`` -> image ``head_right``)."""
        return CameraBaseCfg.get_camera_config(
            prim_path=f"{_link_path(H2D_HEAD_RIGHT_EYE_LINK)}/front_right_cam", pos_offset=(0.0, 0.0, 0.0), rot_offset=_ROS_CAM_IN_XFWD_LINK,
            calib_name="head_right",
        )

    @classmethod
    def wrist_camera(cls, side: str) -> CameraCfg:
        """``side`` = "left" / "right"."""
        pos, rot = compose_pose(
            _DEX1_CAMERA_LINK_POS, _DEX1_CAMERA_LINK_QUAT, _DEX1_CAMERA_LENS_OFFSET, _ROS_CAM_IN_DEX1_CAMERA_LINK
        )
        return CameraBaseCfg.get_camera_config(
            prim_path=f"{_link_path(f'{side}_dex1_base_link')}/{side}_wrist_camera", pos_offset=pos, rot_offset=rot,
            calib_name=f"{side}_wrist", clipping_range=_WRIST_CLIPPING_RANGE,
        )

    @classmethod
    def left_wrist_camera(cls) -> CameraCfg:
        return cls.wrist_camera("left")

    @classmethod
    def right_wrist_camera(cls) -> CameraCfg:
        return cls.wrist_camera("right")
