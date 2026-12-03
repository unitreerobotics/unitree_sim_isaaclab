"""Where the finger pads of a parallel gripper are, from the robot's URDF (no simulator, no per-robot numbers).

A grasp holds when the object sits between the PADS (the flat, parallel part of the two fingers' inner surfaces). The
reach packages define the TCP by a fixed offset in the gripper's base link, which is not necessarily the middle of the
pads (G1-D Dex1: the TCP is at the root end of the pads; an apple centred there sat half in the recess behind the pads,
slid towards the tips while it was lifted and was lost, 2026-11-27). ``pad_span`` measures the pads from the finger
meshes so that the tools can say where they are relative to the commanded point.

    pad_span(urdf, base_link) -> {"axis": approach axis index, "pads_x": [x0, x1], "tip_x": x, "half_gap_open": m,
                                  "width": pad width across the fingers [m]}      (x in the base link frame) or None

The fingers are the prismatic joints below ``base_link``; the approach axis is the base-link axis along which the
fingers are longest. Works for any gripper built like that (Dex1 on G1-D / R1-A7-D / R1-7A / H2-D); None otherwise.
"""
from __future__ import annotations

import functools
import os
import xml.etree.ElementTree as ET

import numpy as np

PAD_TOLERANCE = 0.002  # [m] a part of the inner surface this close to the narrowest gap belongs to the pad
STEP = 0.002  # [m] sampling along the approach axis


def _floats(s, n=3, default=0.0):
    v = [float(x) for x in (s or "").split()]
    return v + [default] * (n - len(v))


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _mesh_file(urdf_path: str, filename: str):
    d = os.path.dirname(os.path.abspath(urdf_path))
    name = filename.split("://")[-1]
    for c in (os.path.join(d, name), os.path.join(d, "meshes", os.path.basename(name))):
        if os.path.isfile(c):
            return c
    base = os.path.basename(name).lower()
    for root, _, files in os.walk(d):
        for f in files:
            if f.lower() == base:
                return os.path.join(root, f)
    return None


def _finger(urdf_path, robot, joint):
    """(vertices at the open end of the travel in the base-link frame, faces, axis in the base-link frame)."""
    import trimesh

    child = joint.find("child").get("link")
    o = joint.find("origin")
    p0 = np.array(_floats(o.get("xyz") if o is not None else ""))
    R0 = _rpy(*_floats(o.get("rpy") if o is not None else ""))
    axis = R0 @ np.array(_floats(joint.find("axis").get("xyz") if joint.find("axis") is not None else "1 0 0"))
    lim = joint.find("limit")
    lo, hi = float(lim.get("lower", 0.0)), float(lim.get("upper", 0.0))
    link = next(l for l in robot.findall("link") if l.get("name") == child)
    geo = link.find("collision") if link.find("collision") is not None else link.find("visual")
    mesh = geo.find("geometry").find("mesh")
    path = _mesh_file(urdf_path, mesh.get("filename"))
    if path is None:
        raise FileNotFoundError(mesh.get("filename"))
    m = trimesh.load(path, force="mesh")
    go = geo.find("origin")
    pg = np.array(_floats(go.get("xyz") if go is not None else ""))
    Rg = _rpy(*_floats(go.get("rpy") if go is not None else ""))
    v = (np.asarray(m.vertices) * np.array(_floats(mesh.get("scale"), 3, 1.0))) @ Rg.T + pg
    v = v @ R0.T + p0
    return v, np.asarray(m.faces), axis, (lo, hi)


@functools.lru_cache(maxsize=16)
def pad_span(urdf_path: str, base_link: str):
    try:
        import trimesh

        robot = ET.parse(urdf_path).getroot()
        joints = [j for j in robot.findall("joint") if j.get("type") == "prismatic"
                  and j.find("parent").get("link") == base_link]
        if len(joints) != 2:
            return None
        fingers = [_finger(urdf_path, robot, j) for j in joints]
        # open: the end of each finger's travel at which the two fingers are farther apart
        def placed(q):
            return [v + ax * (lim[1] if q else lim[0]) for v, _, ax, lim in fingers]
        sep = [abs(float(np.dot(a.mean(0) - b.mean(0), fingers[0][2]))) for a, b in (placed(True), placed(False))]
        verts = placed(sep[0] >= sep[1])
        close = fingers[0][2] / np.linalg.norm(fingers[0][2])  # closing direction (unit, base frame)
        both = np.concatenate(verts)
        ext = both.max(0) - both.min(0)
        ext[int(np.argmax(np.abs(close)))] = -1.0
        ax = int(np.argmax(ext))  # approach axis: the fingers are longest along it
        w = 3 - ax - int(np.argmax(np.abs(close)))  # the third axis: across the fingers
        mid = 0.5 * (verts[0].mean(0) + verts[1].mean(0))
        meshes = [trimesh.Trimesh(v, f, process=False) for v, (_, f, _, _) in zip(verts, fingers)]
        side = [1.0 if float(np.dot(v.mean(0) - mid, close)) > 0 else -1.0 for v in verts]
        xs = np.arange(both[:, ax].min(), both[:, ax].max() + STEP, STEP)
        ws = np.arange(both[:, w].min(), both[:, w].max() + STEP, STEP)
        gap = np.full((len(xs), len(ws)), np.nan)
        origins = np.zeros((len(xs) * len(ws), 3))
        origins[:] = mid
        origins[:, ax] = np.repeat(xs, len(ws))
        origins[:, w] = np.tile(ws, len(xs))
        half = []
        for m, s in zip(meshes, side):
            loc, ray, _ = m.ray.intersects_location(origins, np.tile(close * s, (len(origins), 1)))
            d = np.full(len(origins), np.inf)
            np.minimum.at(d, ray, np.abs((loc - origins[ray]) @ close))
            half.append(d)
        g = (half[0] + half[1]).reshape(len(xs), len(ws))  # full gap; inf where a ray misses a finger
        g[~np.isfinite(g)] = np.nan
        if np.isnan(g).all():
            return None
        gmin = float(np.nanmin(g))
        pad = g <= gmin + 2.0 * PAD_TOLERANCE
        rows = pad.sum(1) >= max(2, int(0.4 * pad.sum(1).max()))  # x samples where the pad is wide enough
        ix = np.nonzero(rows)[0]
        # the longest run of pad rows (a recess / a chamfer interrupts it)
        runs, start = [], ix[0]
        for a, b in zip(ix[:-1], ix[1:]):
            if b != a + 1:
                runs.append((start, a))
                start = b
        runs.append((start, ix[-1]))
        i0, i1 = max(runs, key=lambda r: r[1] - r[0])
        cols = np.nonzero(pad[i0:i1 + 1].any(0))[0]
        return {"axis": ax, "pads_x": [round(float(xs[i0]), 4), round(float(xs[i1]), 4)],
                "tip_x": round(float(both[:, ax].max()), 4), "half_gap_open": round(gmin / 2.0, 4),
                "width": round(float(ws[cols[-1]] - ws[cols[0]]), 4)}
    except Exception:  # noqa: BLE001 - optional information: never in the way of a command
        return None


if __name__ == "__main__":
    import sys

    print(pad_span(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "right_dex1_base_link"))
