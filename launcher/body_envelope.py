#!/usr/bin/env python3
# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Footprint of a robot's body from its URDF meshes: the outline the base's clearance check (base_clearance.py) needs.

For the given joint values (zero by default) every visual mesh of every link is moved into the URDF root frame by
forward kinematics (arm_reach.core.kinematics.UrdfKinematics) and projected on the floor: front / back / left / right
are the largest distances from the root origin, arms and waist included. The root link is the odometry origin of the
base (assumed, as for the base clearance).

envelope(robot, joints) -> {"front", "back", "left", "right"} [m]; over_joint_limits(robot) -> the same, the largest
envelope over the arm and waist joints at their limits (one joint at a time): a pose-independent bound.
"""

from __future__ import annotations

import functools
import math
import os

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF_DIR = os.path.join(REPO, "assets", "urdf")

# robot key (launcher/robot_profiles.py) -> URDF with the arms on it
URDFS = {
    "g1d": os.path.join(URDF_DIR, "g1_d_description", "g1_d.urdf"),
    "r1a7d": os.path.join(URDF_DIR, "r1_d_description", "r1_d_with_dex1_1.urdf"),
    "h2d": os.path.join(URDF_DIR, "h2d_description", "h2d.urdf"),
}


@functools.lru_cache(maxsize=None)
def _model(robot: str):
    """(kinematics, [(link, vertices (N, 3) in the link frame)]) - meshes read once."""
    import trimesh
    import xml.etree.ElementTree as ET

    from arm_reach.core.kinematics import UrdfKinematics

    path = URDFS[robot]
    kin = UrdfKinematics(path)
    root = ET.parse(path).getroot()
    base_dir = os.path.dirname(path)
    meshes = []
    for link in root.findall("link"):
        for vis in link.findall("visual"):
            g = vis.find("geometry/mesh")
            if g is None:
                continue
            m = trimesh.load(_mesh_file(base_dir, g.get("filename")), force="mesh")
            o = vis.find("origin")
            xyz = [float(v) for v in (o.get("xyz") if o is not None and o.get("xyz") else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy") if o is not None and o.get("rpy") else "0 0 0").split()]
            v = np.asarray(m.vertices, float)
            scale = g.get("scale")
            if scale:  # the mesh's own scale first, then its place in the link
                v = v * np.asarray([float(s) for s in scale.split()])
            T = _pose(xyz, rpy)
            v = v @ np.asarray(T[:3, :3]).T + np.asarray(T[:3, 3])
            meshes.append((link.get("name"), v))
    return kin, meshes


def _mesh_file(base_dir: str, filename: str) -> str:
    """The URDF's mesh path, as written or under the robot's meshes folder (the G1-D files sit in meshes/meshes)."""
    name = os.path.basename(filename)
    for cand in (os.path.join(base_dir, filename), os.path.join(base_dir, "meshes", filename),
                 os.path.join(base_dir, "meshes", "meshes", name)):
        if os.path.isfile(cand):
            return cand
    raise FileNotFoundError(f"mesh {filename!r} of the URDF in {base_dir} not found")


def _pose(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                  [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                  [-sp, cp * sr, cp * cr]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, xyz
    return T


def envelope(robot: str, joints: dict | None = None) -> dict:
    """Outline of the body at these joint values (URDF joint name -> rad or m; missing ones are zero)."""
    import torch

    kin, meshes = _model(robot)
    q = torch.zeros(1, len(kin.joint_names), dtype=torch.float64)
    for name, val in (joints or {}).items():
        if name not in kin.joint_names:
            raise KeyError(f"{robot}: no joint {name!r} in the URDF")
        q[0, kin.joint_names.index(name)] = float(val)
    fk = kin.forward(q, sorted({l for l, _ in meshes}))
    xs, ys = [], []
    for link, v in meshes:
        p, R = (t[0].numpy().astype(float) for t in fk[link])
        w = v @ R.T + p
        xs.append(w[:, 0])
        ys.append(w[:, 1])
    x, y = np.concatenate(xs), np.concatenate(ys)
    return {"front": round(float(max(x.max(), 0.0)), 3), "back": round(float(max(-x.min(), 0.0)), 3),
            "left": round(float(max(y.max(), 0.0)), 3), "right": round(float(max(-y.min(), 0.0)), 3)}


def upper_joint_limits(robot: str) -> dict:
    """Arm and waist joints of the URDF with their limits: name -> (lower, upper)."""
    import xml.etree.ElementTree as ET

    out = {}
    for j in ET.parse(URDFS[robot]).getroot().findall("joint"):
        if j.get("type") != "revolute" or any(k in j.get("name", "") for k in ("wheel", "caster")):
            continue
        lim = j.find("limit")
        if lim is None:
            continue
        out[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
    return out


def over_joint_limits(robot: str) -> dict:
    """Largest envelope over the upper-body joints, each moved alone to its limits (zero elsewhere)."""
    best = {"front": 0.0, "back": 0.0, "left": 0.0, "right": 0.0}
    for name, (lo, hi) in upper_joint_limits(robot).items():
        for val in (lo, hi):
            e = envelope(robot, {name: val})
            best = {k: max(best[k], e[k]) for k in best}
    return best


@functools.lru_cache(maxsize=None)
def default_footprint(robot: str) -> dict:
    """The footprint used when the caller gives none: the envelope over the upper-body joint limits (pose-independent,
    so it holds whatever the arms and waist are doing)."""
    return over_joint_limits(robot)
