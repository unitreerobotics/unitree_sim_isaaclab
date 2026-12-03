# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Robot URDF -> compact 3D model for the launcher's browser views (three.js, launcher/web/arm3d.js).

numpy only (the launcher may run in a plain Python): the visual meshes (STL, binary or ASCII) are simplified by vertex
clustering on a voxel grid (the shape stays, the size drops ~10x), every link keeps its URDF color, the joint tree
(origins, axes, types) is passed on so that the browser poses the robot by itself (forward kinematics in three.js).
Meshes are found like robots/robot_assets.py does (the path as written, else the file name anywhere below the URDF
folder). The result is cached in data/launcher/urdf_model/ (keyed by the URDF and its meshes' modification times).
"""

from __future__ import annotations

import base64
import hashlib
import json
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np

from launcher.config import DATA_DIR

CACHE_DIR = os.path.join(DATA_DIR, "urdf_model")
VERSION = 1
GREY = [0.75, 0.75, 0.77, 1.0]


# ------------------------------------------------------------------------------------------------ STL
def read_stl(path: str) -> tuple[np.ndarray, np.ndarray]:
    """(vertices (n, 3) float32, faces (m, 3) int32) of a binary or ASCII STL (vertices shared by position)."""
    with open(path, "rb") as f:
        data = f.read()
    tris = None
    if len(data) >= 84:
        n = struct.unpack_from("<I", data, 80)[0]
        if 84 + 50 * n == len(data):  # binary
            rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
            tris = rec["v"].astype(np.float32)
    if tris is None:  # ASCII
        vals = [line.split()[1:4] for line in data.decode("ascii", "ignore").splitlines() if line.strip().startswith("vertex")]
        tris = np.asarray(vals, dtype=np.float32).reshape(-1, 3, 3)
    verts, inv = np.unique(tris.reshape(-1, 3), axis=0, return_inverse=True)
    return verts, inv.reshape(-1, 3).astype(np.int32)


def simplify(verts: np.ndarray, faces: np.ndarray, voxel: float) -> tuple[np.ndarray, np.ndarray]:
    """Vertex clustering: vertices in one voxel merge into their mean; collapsed / duplicate faces are dropped."""
    if voxel <= 0 or len(faces) < 200:
        return verts, faces
    key = np.floor(verts / voxel).astype(np.int64)
    _, cluster, counts = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    cluster = cluster.reshape(-1)
    new_v = np.zeros((len(counts), 3), np.float64)
    np.add.at(new_v, cluster, verts)
    new_v /= counts[:, None]
    f = cluster[faces]
    ok = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = f[ok]
    if len(f):
        f = np.unique(np.sort(f, axis=1), axis=0, return_index=True)[1]
        f = cluster[faces][ok][np.sort(f)]
    used, f = np.unique(f, return_inverse=True)
    return new_v[used].astype(np.float32), f.reshape(-1, 3).astype(np.int32)


# ------------------------------------------------------------------------------------------------ URDF
def _xyz_rpy(el):
    o = el.find("origin") if el is not None else None
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return xyz, rpy


def _mesh_index(urdf_dir: str) -> dict:
    out = {}
    for root, _, files in os.walk(urdf_dir):
        for name in files:
            out.setdefault(name.lower(), os.path.join(root, name))
    return out


def _resolve(filename: str, urdf_dir: str, index: dict) -> str | None:
    path = filename
    if path.startswith("package://"):
        path = path[len("package://"):].split("/", 1)[-1]
    elif path.startswith("file://"):
        path = path[len("file://"):]
    cand = path if os.path.isabs(path) else os.path.join(urdf_dir, path)
    return cand if os.path.isfile(cand) else index.get(os.path.basename(path).lower())


def _b64(arr: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(arr).tobytes()).decode("ascii")


def build(urdf_path: str, voxel: float = 0.004) -> dict:
    """The model dict (see module doc); meshes as base64 float32 positions / uint32 indices, metres, link frames."""
    urdf_path = os.path.abspath(urdf_path)
    root = ET.parse(urdf_path).getroot()
    urdf_dir = os.path.dirname(urdf_path)
    index = _mesh_index(urdf_dir)
    materials = {}
    for m in root.findall("material"):
        c = m.find("color")
        if c is not None:
            materials[m.get("name")] = [float(v) for v in c.get("rgba").split()]
    joints = []
    children = set()
    for j in root.findall("joint"):
        xyz, rpy = _xyz_rpy(j)
        ax = j.find("axis")
        lim = j.find("limit")
        child = j.find("child").get("link")
        children.add(child)
        joints.append({"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"), "child": child,
                       "xyz": xyz, "rpy": rpy, "axis": [float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()],
                       "lower": float(lim.get("lower", 0)) if lim is not None and lim.get("lower") else None,
                       "upper": float(lim.get("upper", 0)) if lim is not None and lim.get("upper") else None})
    links = [ln.get("name") for ln in root.findall("link")]
    base = next(n for n in links if n not in children)
    meshes, visuals, cache = [], [], {}
    for ln in root.findall("link"):
        for v in ln.findall("visual"):
            g = v.find("geometry/mesh")
            if g is None:
                continue
            path = _resolve(g.get("filename", ""), urdf_dir, index)
            if path is None:
                continue
            scale = [float(s) for s in g.get("scale", "1 1 1").split()]
            key = (path, tuple(scale))
            if key not in cache:
                verts, faces = read_stl(path)
                verts = verts * np.asarray(scale, np.float32)
                ext = float((verts.max(0) - verts.min(0)).max()) if len(verts) else 0.0
                verts, faces = simplify(verts, faces, min(voxel, ext / 40.0))  # small parts (fingers) keep their shape
                cache[key] = len(meshes)
                meshes.append({"p": _b64(verts.astype(np.float32)), "i": _b64(faces.astype(np.uint32)), "n": int(len(faces))})
            mat = v.find("material")
            color = GREY
            if mat is not None:
                c = mat.find("color")
                color = [float(x) for x in c.get("rgba").split()] if c is not None else materials.get(mat.get("name"), GREY)
            xyz, rpy = _xyz_rpy(v)
            visuals.append({"link": ln.get("name"), "mesh": cache[key], "xyz": xyz, "rpy": rpy, "color": color})
    return {"version": VERSION, "urdf": os.path.basename(urdf_path), "base": base, "joints": joints, "visuals": visuals,
            "meshes": meshes, "triangles": int(sum(m["n"] for m in meshes))}


def cached(urdf_path: str, voxel: float = 0.004) -> dict:
    """build() with a disk cache (rebuilt when the URDF or one of the mesh files changes)."""
    urdf_path = os.path.abspath(urdf_path)
    urdf_dir = os.path.dirname(urdf_path)
    stamp = [os.path.getmtime(urdf_path)]
    for rootdir, _, files in os.walk(urdf_dir):
        stamp += [os.path.getmtime(os.path.join(rootdir, f)) for f in files if f.lower().endswith(".stl")]
    key = hashlib.sha1(json.dumps([urdf_path, max(stamp), len(stamp), voxel, VERSION]).encode()).hexdigest()[:16]
    path = os.path.join(CACHE_DIR, f"{os.path.splitext(os.path.basename(urdf_path))[0]}_{key}.json")
    if os.path.isfile(path):
        with open(path) as f:
            return json.load(f)
    model = build(urdf_path, voxel)
    os.makedirs(CACHE_DIR, exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(model, f, separators=(",", ":"))
    os.replace(tmp, path)
    return model
