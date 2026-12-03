# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Viewport camera that follows the robot (over-the-shoulder chase view).

A plain USD camera (no camera sensor, so it costs nothing unless the viewport looks through it) placed close
behind and above the robot's head. It follows the robot position and heading (yaw only - pitch / roll and the
bobbing of walking are not followed, which keeps the view steady); heading and head height are low-pass filtered.

Occlusion: a sphere is swept (PhysX scene query) from the robot's head to the desired camera position; when a
collider of the scene (wall, shelf, door, ...) is in between, the camera moves in front of it at once and eases
back out once the way is free. The closer it gets, the higher it rises (up to ``rise`` above its normal height, as
far as the ceiling allows), so that it looks over the robot's head instead of at its back. The robot's own
colliders are ignored. Scene queries need ``sim.enable_scene_query_support`` (sim_main.py sets it; Isaac Lab only
enables it with a local GUI); without them the camera simply stays at its distance.
"""

from __future__ import annotations

import math

FOLLOW_CAMERA_PATH = "/World/FollowCamera"


class FollowCamera:
    def __init__(self, env, asset_name: str = "robot", prim_path: str = FOLLOW_CAMERA_PATH,
                 distance: float = 1.1, above_head: float = 0.35, look_below_head: float = 0.45, look_ahead: float = 0.6,
                 focal_length: float = 14.0, yaw_smoothing: float = 0.15, height_smoothing: float = 0.1,
                 min_distance: float = 0.3, probe_radius: float = 0.12, ease_out: float = 0.08, rise: float = 0.45,
                 azimuth_deg: float = 0.0):
        """distance: horizontal distance behind the robot's head [m]; above_head: camera height above the robot's
        highest body; look_below_head / look_ahead: aim point below the head and in front of the robot (the hands /
        the work area); min_distance: closest camera position when something is in between; rise: extra height
        when the camera is pulled in all the way (looks over the head); azimuth_deg: camera direction around the
        robot, 0 = straight behind, > 0 = behind its left side (3/4 view, e.g. task preview images)."""
        import omni.usd
        from pxr import Gf, UsdGeom

        self._env = env
        self._robot = env.scene[asset_name]
        self._distance, self._above, self._below, self._ahead = distance, above_head, look_below_head, look_ahead
        self._min_distance, self._radius, self._ease_out, self._rise = min_distance, probe_radius, ease_out, rise
        self._alpha, self._alpha_h = yaw_smoothing, height_smoothing
        self._azimuth = math.radians(azimuth_deg)
        self._yaw = self._head = None
        self._frac = 1.0  # current camera distance / desired distance (< 1: pulled in by an obstacle)
        self._last = None
        self._robot_prefix = self._robot.cfg.prim_path.replace("env_.*", "env_0")
        self._sq = None
        try:
            from omni.physx import get_physx_scene_query_interface

            self._sq = get_physx_scene_query_interface()
        except Exception as e:  # no PhysX: no occlusion handling
            print(f"[camera] follow camera without occlusion handling: {e}")
        stage = omni.usd.get_context().get_stage()
        cam = UsdGeom.Camera.Define(stage, prim_path)
        cam.CreateFocalLengthAttr(focal_length)
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.03, 1.0e5))
        self._op = UsdGeom.Xformable(cam.GetPrim()).MakeMatrixXform()
        self.path = prim_path
        self.update(force=True)

    @staticmethod
    def _t(a):
        return a.torch if hasattr(a, "torch") else a

    def _robot_pose(self):
        d = self._robot.data
        pos = self._t(d.root_pos_w)[0]
        x, y, z, w = (float(v) for v in self._t(d.root_quat_w)[0])  # xyzw
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        try:
            top = float(self._t(d.body_pos_w)[0][:, 2].max())  # highest body origin (head / lifted torso)
        except Exception:
            top = float(pos[2]) + 1.0
        return float(pos[0]), float(pos[1]), top, yaw

    def _free_fraction(self, origin, eye, margin: float = 0.0, ignore_start: bool = False) -> float:
        """Fraction of the way origin -> eye that is free of scene colliders (1.0: nothing in between), ``margin``
        short of the first hit. ``ignore_start``: ignore colliders the probe already touches at ``origin``."""
        if self._sq is None:
            return 1.0
        v = [e - o for e, o in zip(eye, origin)]
        length = math.sqrt(sum(c * c for c in v))
        if length < 1e-6:
            return 1.0
        unit = [c / length for c in v]
        hit = [length]

        def report(h):
            path = h.rigid_body or h.collision or ""
            if path.startswith(self._robot_prefix) or (ignore_start and h.distance <= 1e-4):
                return True  # the robot itself (or what touches the start): keep looking
            hit[0] = min(hit[0], max(0.0, h.distance - margin))
            return True

        try:
            self._sq.sweep_sphere_all(self._radius, tuple(origin), tuple(unit), length, report)
        except Exception as e:
            print(f"[camera] follow camera occlusion check disabled: {e}")
            self._sq = None
            return 1.0
        return max(0.0, min(1.0, hit[0] / length))

    def update(self, force: bool = False) -> None:
        from pxr import Gf

        px, py, top, yaw = self._robot_pose()
        if self._yaw is None or force:
            self._yaw, self._head = yaw, top
        else:  # low-pass heading (shortest angle) and head height
            self._yaw += self._alpha * math.atan2(math.sin(yaw - self._yaw), math.cos(yaw - self._yaw))
            self._head += self._alpha_h * (top - self._head)
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        pivot = (px, py, self._head)  # the camera orbits the robot's head
        ca, sa = math.cos(self._yaw - self._azimuth), math.sin(self._yaw - self._azimuth)
        eye_full = (px - self._distance * ca, py - self._distance * sa, self._head + self._above)
        free = self._free_fraction(pivot, eye_full, margin=0.05)
        min_frac = min(1.0, self._min_distance / self._distance)
        want = max(min_frac, free)
        # pull in at once (never look through a wall), ease back out (no jumping when passing an obstacle)
        self._frac = want if want < self._frac else self._frac + self._ease_out * (want - self._frac)
        key = (round(px, 3), round(py, 3), round(self._yaw, 3), round(self._head, 3), round(self._frac, 3))
        if key == self._last and not force:
            return  # nothing changed: no USD write
        self._last = key
        f = self._frac
        eye = [p + f * (e - p) for p, e in zip(pivot, eye_full)]
        if f < 1.0 and self._rise > 0.0:  # pulled in: rise to look over the head (not into the ceiling)
            up = self._rise * (1.0 - f) / (1.0 - min_frac) if min_frac < 1.0 else 0.0
            if up > 0:
                up *= self._free_fraction(eye, (eye[0], eye[1], eye[2] + up), margin=0.05, ignore_start=True)
            eye[2] += up
        eye = Gf.Vec3d(*eye)
        target = Gf.Vec3d(px + self._ahead * c, py + self._ahead * s, self._head - self._below)
        view = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1))  # world -> camera (USD / OpenGL camera)
        self._op.Set(view.GetInverse())
