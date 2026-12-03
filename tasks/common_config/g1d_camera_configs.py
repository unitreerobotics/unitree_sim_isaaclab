# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
Camera presets for the Unitree G1-D (independent of the G1 presets in camera_configs.py).

Mounts come from the real-robot calibration (see camera_calibration.py), whatever robot it was calibrated with;
the G1-D asset only serves when the calibration has no usable entry (or names a link the asset does not have):

* head stereo: ``handeye.head`` (``T_link_cam`` / ``T_link_cam_right`` in its ``parent_link``). Fallback:
  ``Body_Depth_Camera_Link`` of the URDF, the pair centered at y = -0.0325 (the camera module mesh spans
  y in [-0.0709, 0.0059], front face at x = 0), right eye by the head_stereo extrinsic. Intrinsics: head_left / head_right.
* wrist, Dex1: the hand-eye result of the file if it was calibrated with a G1-D Dex1 (g1_d_with_dex1_1), else the
  R1-D wrist calibration (same Dex1-1 gripper: the camera pose in ``<side>_dex1_base_link``, see
  ``camera_calibration.dex1_wrist_from_r1d``), else the asset's ``<side>_dex1_camera_link`` (on top of the gripper,
  looking 30 deg down at the fingers; optical axis = link +x, image up = link +y, lens 2.4 mm in front of the link origin).
* wrist, Dex3: the hand-eye result ``T_wrist_cam`` (relative to its ``reference_link``), else a former calibration
  of a Dex3 G1-D.
  Intrinsics: left_wrist / right_wrist.

Link prim paths are resolved from the asset (URDF importer nests links), so the presets work for
the URDF and a converted USD alike.
"""

from __future__ import annotations

import os

from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass

from robots.robot_assets import robot_link_prim_path
from robots.unitree_g1d import G1D_DEX1_ASSET, G1D_DEX3_ASSET

from .camera_calibration import (log_once, compose_pose, dex1_wrist_from_r1d, get_handeye, get_head_mount, get_stereo_extrinsic,
                                 handeye_urdf_name, rotmat_to_quat_xyzw)
from .camera_configs import CameraBaseCfg

G1D_HEAD_CAMERA_LINK = "Body_Depth_Camera_Link"
G1D_HEAD_MODULE_CENTER_Y = -0.0325
G1D_DEFAULT_STEREO_BASELINE = 0.060
# ROS camera frame (x right, y down, z forward) in a link frame with x forward / z up
_ROS_CAM_IN_XFWD_LINK = (-0.5, 0.5, -0.5, 0.5)
_ROBOT_PRIM = "/World/envs/env_.*/Robot"
# ROS camera in <side>_dex1_camera_link: z (forward) = link x, y (down) = -link y, x (right) = link z
_ROS_CAM_IN_DEX1_CAMERA_LINK = rotmat_to_quat_xyzw([[0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]])
_DEX1_CAMERA_LENS_OFFSET = (0.0024, 0.0, 0.0)
# the gripper fingers are only ~9 cm in front of the wrist camera: near plane 1 cm (default 0.1 m clips them)
_WRIST_CLIPPING_RANGE = (0.01, 1.0e5)
# Fallback for a Dex3 robot without a usable hand-eye calibration: a calibration of a Dex3 G1-D (g1_d.urdf), relative to
# <side>_wrist_yaw_link (pos, quat xyzw); g1_d_dex3_1.urdf has no wrist camera link of its own.
_DEX3_WRIST_FALLBACK = {
    "left": ((0.047395, -0.030489, 0.002190), (0.707696, -0.018059, 0.706069, 0.017519)),
    "right": ((0.052045, 0.024764, -0.001915), (-0.031753, 0.698723, 0.035901, 0.713785)),
}


def _link_path(link: str, asset: str = G1D_DEX1_ASSET) -> str:
    return f"{_ROBOT_PRIM}/{robot_link_prim_path(asset, link)}"


def _asset(hand: str) -> str:
    return G1D_DEX3_ASSET if hand == "dex3" else G1D_DEX1_ASSET


def _head_stereo_poses(hand: str = "dex1"):
    """(link, left, right): the head camera link and the eye poses in it; each (pos, quat xyzw), ROS camera frame."""
    mount = get_head_mount(_asset(hand))
    if mount is not None:
        log_once(f"[g1d_camera_configs] head cameras: calibrated head mount ({mount[0]})")
        return mount
    log_once(f"[g1d_camera_configs] head cameras: no usable calibrated head mount, using {G1D_HEAD_CAMERA_LINK}")
    rel = get_stereo_extrinsic("head_right")
    if rel is None:
        log_once(f"[g1d_camera_configs] no head_stereo extrinsic, using a parallel {G1D_DEFAULT_STEREO_BASELINE * 1000:.0f} mm baseline")
        rel = ((G1D_DEFAULT_STEREO_BASELINE, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    left = ((0.0, G1D_HEAD_MODULE_CENTER_Y + 0.5 * rel[0][0], 0.0), _ROS_CAM_IN_XFWD_LINK)
    return G1D_HEAD_CAMERA_LINK, left, compose_pose(*left, *rel)


@configclass
class G1DCameraPresets:
    """Calibrated cameras of the G1-D."""

    @classmethod
    def head_left_camera(cls, hand: str = "dex1") -> CameraCfg:
        """head stereo left eye (scene key ``front_camera`` -> image ``head``). ``hand``: "dex1" / "dex3" (asset)."""
        link, (pos, rot), _ = _head_stereo_poses(hand)
        return CameraBaseCfg.get_camera_config(
            prim_path=f"{_link_path(link, _asset(hand))}/front_cam", pos_offset=pos, rot_offset=rot, calib_name="head_left"
        )

    @classmethod
    def head_right_camera(cls, hand: str = "dex1") -> CameraCfg:
        """head stereo right eye (scene key ``front_right_camera`` -> image ``head_right``)."""
        link, _, (pos, rot) = _head_stereo_poses(hand)
        return CameraBaseCfg.get_camera_config(
            prim_path=f"{_link_path(link, _asset(hand))}/front_right_cam", pos_offset=pos, rot_offset=rot, calib_name="head_right"
        )

    @classmethod
    def wrist_camera(cls, side: str, hand: str = "dex1") -> CameraCfg:
        """``side`` = "left" / "right"; ``hand`` = "dex1" / "dex3" (selects the robot asset)."""
        asset = _asset(hand)
        he = get_handeye(f"{side}_arm", robot_asset=asset)
        r1d = None
        if hand != "dex3" and handeye_urdf_name(f"{side}_arm") != os.path.splitext(os.path.basename(asset))[0]:
            he, r1d = None, dex1_wrist_from_r1d(side)  # no G1-D Dex1 calibration: the R1-D one (same gripper)
        if he is not None:
            link, pos, rot = he
            log_once(f"[g1d_camera_configs] {side} wrist camera: hand-eye calibration ({link})")
        elif r1d is not None:
            link, (pos, rot) = f"{side}_dex1_base_link", r1d
            log_once(f"[g1d_camera_configs] {side} wrist camera: R1-D wrist calibration ({link})")
        elif hand == "dex3":  # Dex3 URDF without a usable calibration: the calibrated wrist pose of the Dex3 G1-D
            link = f"{side}_wrist_yaw_link"
            pos, rot = _DEX3_WRIST_FALLBACK[side]
            log_once(f"[g1d_camera_configs] {side} wrist camera: default Dex3 wrist mount ({link})")
        else:  # camera link of the robot asset (URDF or USD)
            link, pos, rot = f"{side}_dex1_camera_link", _DEX1_CAMERA_LENS_OFFSET, _ROS_CAM_IN_DEX1_CAMERA_LINK
            log_once(f"[g1d_camera_configs] {side} wrist camera: robot asset mount ({link})")
        return CameraBaseCfg.get_camera_config(
            prim_path=f"{_link_path(link, asset)}/{side}_wrist_camera", pos_offset=pos, rot_offset=rot, calib_name=f"{side}_wrist",
            clipping_range=_WRIST_CLIPPING_RANGE,
        )

    @classmethod
    def left_wrist_camera(cls, hand: str = "dex1") -> CameraCfg:
        return cls.wrist_camera("left", hand)

    @classmethod
    def right_wrist_camera(cls, hand: str = "dex1") -> CameraCfg:
        return cls.wrist_camera("right", hand)
