# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
Camera presets for the Unitree H2-D: mounts from the calibration file (whatever robot it was calibrated with), the
robot asset only where the calibration has no usable entry (or names a link the asset does not have).

* head stereo: ``handeye.head`` (``T_link_cam`` / ``T_link_cam_right`` in its ``parent_link``, head_yaw_link).
  Fallback: ``head_left_eye_link`` / ``head_right_eye_link`` of the URDF (x forward, +-3 cm), looking straight forward.
  Intrinsics: calibration head_left / head_right if usable.
* wrist: the hand-eye result ``T_wrist_cam``. Fallback: on top of the Dex1 gripper, looking 30 deg down at the fingers -
  the G1-D Dex1-1 mount (``<side>_dex1_camera_link`` of g1_d_with_dex1_1.urdf: a fixed joint of the gripper base link;
  optical axis = link +x, image up = link +y, lens 2.4 mm in front of the link origin) in the ``<side>_dex1_base_link``
  of the H2-D URDF. Intrinsics: left_wrist / right_wrist if usable.
"""

from __future__ import annotations

from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass

from robots.robot_assets import robot_link_prim_path
from robots.unitree_h2d import H2D_DEX1_ASSET

from .camera_calibration import compose_pose, get_handeye, get_head_mount, log_once, rotmat_to_quat_xyzw, rpy_to_quat_xyzw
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


def _head_mounts():
    """[(link, pos, quat xyzw)] of the left and right eye: the calibrated head mount, else the URDF eye links."""
    mount = get_head_mount(H2D_DEX1_ASSET)
    if mount is not None:
        log_once(f"[h2d_camera_configs] head cameras: calibrated head mount ({mount[0]})")
        return [(mount[0], *mount[1]), (mount[0], *mount[2])]
    log_once("[h2d_camera_configs] head cameras: no usable calibrated head mount, using the URDF eye links")
    return [(H2D_HEAD_LEFT_EYE_LINK, (0.0, 0.0, 0.0), _ROS_CAM_IN_XFWD_LINK),
            (H2D_HEAD_RIGHT_EYE_LINK, (0.0, 0.0, 0.0), _ROS_CAM_IN_XFWD_LINK)]


@configclass
class H2DCameraPresets:
    """Cameras of the H2-D."""

    @classmethod
    def head_left_camera(cls) -> CameraCfg:
        """head stereo left eye (scene key ``front_camera`` -> image ``head``)."""
        link, pos, rot = _head_mounts()[0]
        return CameraBaseCfg.get_camera_config(
            prim_path=f"{_link_path(link)}/front_cam", pos_offset=pos, rot_offset=rot, calib_name="head_left",
        )

    @classmethod
    def head_right_camera(cls) -> CameraCfg:
        """head stereo right eye (scene key ``front_right_camera`` -> image ``head_right``)."""
        link, pos, rot = _head_mounts()[1]
        return CameraBaseCfg.get_camera_config(
            prim_path=f"{_link_path(link)}/front_right_cam", pos_offset=pos, rot_offset=rot, calib_name="head_right",
        )

    @classmethod
    def wrist_camera(cls, side: str) -> CameraCfg:
        """``side`` = "left" / "right"."""
        he = get_handeye(f"{side}_arm", robot_asset=H2D_DEX1_ASSET)
        if he is not None:
            link, pos, rot = he
            log_once(f"[h2d_camera_configs] {side} wrist camera: hand-eye calibration ({link})")
        else:
            link = f"{side}_dex1_base_link"
            pos, rot = compose_pose(
                _DEX1_CAMERA_LINK_POS, _DEX1_CAMERA_LINK_QUAT, _DEX1_CAMERA_LENS_OFFSET, _ROS_CAM_IN_DEX1_CAMERA_LINK
            )
            log_once(f"[h2d_camera_configs] {side} wrist camera: robot asset mount ({link})")
        return CameraBaseCfg.get_camera_config(
            prim_path=f"{_link_path(link)}/{side}_wrist_camera", pos_offset=pos, rot_offset=rot,
            calib_name=f"{side}_wrist", clipping_range=_WRIST_CLIPPING_RANGE,
        )

    @classmethod
    def left_wrist_camera(cls) -> CameraCfg:
        return cls.wrist_camera("left")

    @classmethod
    def right_wrist_camera(cls) -> CameraCfg:
        return cls.wrist_camera("right")
