# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Analysis of an arbitrary USD scene for task generation (pxr only, no simulator needed).

Finds what a manipulation task needs: free rigid bodies (graspable objects and heavy furniture), articulations,
static colliders, support surfaces (the collider top an object rests on), floor, lights, cameras, physics scenes,
markers (``RobotBase``, ``TargetZone``), units and up axis.

All boxes and triangles are task coordinates (Frame): metres, Z up, the floor at z 0 - the scene is scaled
(metersPerUnit), rotated (Y up) and shifted (floor height) the way the generated task places it. Colliders are the
geometry PhysX collides with: mesh approximations (convexHull, boundingCube, ...), tessellated implicit shapes,
PointInstancer instances, a plane collider as an infinite floor.
"""

from __future__ import annotations

import math
import os
import re
from dataclasses import dataclass, field

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

GRASPABLE_MAX_MASS = 3.0  # [kg]
GRASPABLE_MAX_SIZE = 0.30  # [m] largest bounding box edge
FLOOR_MAX_Z = 0.05  # [m] a collider whose top is below this is floor
SUPPORT_MAX_Z = 2.0  # [m] highest work surface considered


@dataclass
class Box:
    lo: tuple
    hi: tuple

    @property
    def center(self):
        return tuple((a + b) / 2 for a, b in zip(self.lo, self.hi))

    @property
    def size(self):
        return tuple(b - a for a, b in zip(self.lo, self.hi))

    def contains_xy(self, x, y, margin=0.0):
        return self.lo[0] - margin <= x <= self.hi[0] + margin and self.lo[1] - margin <= y <= self.hi[1] + margin

    def overlaps(self, other: "Box") -> bool:
        return all(self.lo[i] < other.hi[i] and other.lo[i] < self.hi[i] for i in range(3))

    def __str__(self):
        return "x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f]" % (self.lo[0], self.hi[0], self.lo[1], self.hi[1], self.lo[2], self.hi[2])


@dataclass
class Collider:
    path: str
    box: Box
    body: str | None  # rigid body / articulation link it belongs to (None: static)
    dynamic: bool  # belongs to a free (non-kinematic) rigid body outside articulations
    tris: np.ndarray | None = None  # (N, 3, 3) triangles of what PhysX collides with (None: infinite plane)
    infinite: bool = False  # PhysX plane: unbounded floor at box.lo[2]

    def top_at(self, x, y, z_max):
        """Highest surface point of this collider at (x, y) not above z_max, or None."""
        if self.tris is None:
            if self.box.contains_xy(x, y) and self.box.hi[2] <= z_max:
                return self.box.hi[2]
            return None
        t = self.tris
        a, b, c = t[:, 0], t[:, 1], t[:, 2]
        v0, v1 = b[:, :2] - a[:, :2], c[:, :2] - a[:, :2]
        v2 = np.array([x, y]) - a[:, :2]
        den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]
        ok = np.abs(den) > 1e-12
        den = np.where(ok, den, 1.0)
        u = (v2[:, 0] * v1[:, 1] - v1[:, 0] * v2[:, 1]) / den
        v = (v0[:, 0] * v2[:, 1] - v2[:, 0] * v0[:, 1]) / den
        inside = ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
        if not inside.any():
            return None
        z = a[:, 2] + u * (b[:, 2] - a[:, 2]) + v * (c[:, 2] - a[:, 2])
        z = z[inside & (z <= z_max + 1e-6)]
        return float(z.max()) if z.size else None

    def overlaps(self, box: Box) -> bool:
        if not self.box.overlaps(box):
            return False
        if self.tris is None:
            return True
        lo, hi = np.array(box.lo), np.array(box.hi)
        tlo, thi = self.tris.min(axis=1), self.tris.max(axis=1)
        return bool(((tlo < hi) & (thi > lo)).all(axis=1).any())


@dataclass
class Body:
    path: str
    box: Box
    mass: float | None
    kinematic: bool
    in_articulation: bool

    @property
    def graspable(self):
        return (not self.in_articulation and not self.kinematic and (self.mass is None or self.mass <= GRASPABLE_MAX_MASS)
                and max(self.box.size) <= GRASPABLE_MAX_SIZE)


@dataclass
class SceneInfo:
    usd_path: str
    root: str  # path of the default prim
    meters_per_unit: float
    up_axis: str
    bodies: list = field(default_factory=list)
    articulations: list = field(default_factory=list)
    colliders: list = field(default_factory=list)
    physics_scenes: list = field(default_factory=list)
    cameras: list = field(default_factory=list)
    lights: int = 0
    markers: dict = field(default_factory=dict)  # name -> (Box, yaw [rad])
    has_floor: bool = False
    bounds: Box | None = None
    missing: list = field(default_factory=list)  # asset paths of references / payloads / sublayers that do not open
    default_prim: bool = True  # the USD has a defaultPrim (else the task references root_prims one by one)
    root_prims: list = field(default_factory=list)  # prims the task references (the default prim or all root prims)
    floor_z: float = 0.0  # [m] floor height of the USD (task frame before the shift); the task moves the scene by -floor_z
    floor_source: str | None = None  # "colliders" / "visual" / None (no floor found)
    frame: object = None  # Frame: USD world -> task coordinates
    visuals: list = field(default_factory=list)  # (prim, triangles) of the visible geometry, task coordinates
    stage: object = None  # the opened Usd.Stage

    # ------------------------------------------------------------------ queries
    def rel(self, path: str) -> str:
        """Path relative to the default prim (how the scene is referenced in the task)."""
        return path[len(self.root):].lstrip("/") if path.startswith(self.root) else path.lstrip("/")

    def body(self, path: str) -> Body | None:
        p = path if path.startswith("/") else f"{self.root}/{path}"
        return next((b for b in self.bodies if b.path == p), None)

    def body_of(self, path: str) -> Body | None:
        """Rigid body containing ``path`` (or the body itself)."""
        p = path if path.startswith("/") else f"{self.root}/{path}"
        best = None
        for b in self.bodies:
            if p == b.path or p.startswith(b.path + "/"):
                if best is None or len(b.path) > len(best.path):
                    best = b
        return best

    def graspables(self):
        return [b for b in self.bodies if b.graspable]

    def support_below(self, x, y, z_max, exclude=()):
        """Collider with the highest surface at (x, y) not above ``z_max`` (and not floor); (Collider, top) or None."""
        best, best_z = None, None
        z_max = min(z_max, SUPPORT_MAX_Z)
        for c in self.colliders:
            if any(c.path == e or c.path.startswith(e + "/") for e in exclude):
                continue
            if not c.box.contains_xy(x, y) or c.box.lo[2] > z_max:
                continue
            z = c.top_at(x, y, z_max + 0.02)
            if z is None or z <= FLOOR_MAX_Z:
                continue
            if best is None or z > best_z:
                best, best_z = c, z
        return (best, best_z) if best is not None else None

    def support_surface(self, support: Collider, top: float, x: float, y: float, tol=0.01, exclude=()):
        """Extent of the level surface at height ``top`` around (x, y): the support collider (for a mesh, its
        triangles at that height) grown by touching colliders with the same top (one table top / counter)."""
        if support.tris is not None:
            near = (np.abs(support.tris[:, :, 2] - top) < tol).all(axis=1)
            t = support.tris[near]
            if len(t):
                lo, hi = list(t.reshape(-1, 3).min(axis=0)), list(t.reshape(-1, 3).max(axis=0))
            else:
                lo, hi = [x - 0.05, y - 0.05, top], [x + 0.05, y + 0.05, top]
        else:
            lo, hi = list(support.box.lo), list(support.box.hi)
        changed = True
        members = {support.path}
        while changed:
            changed = False
            for c in self.colliders:
                if c.path in members or any(c.path == e or c.path.startswith(e + "/") for e in exclude):
                    continue
                if abs(c.box.hi[2] - top) > tol or c.box.size[0] * c.box.size[1] < 0.01:
                    continue
                if c.box.lo[0] <= hi[0] + 0.01 and c.box.hi[0] >= lo[0] - 0.01 and c.box.lo[1] <= hi[1] + 0.01 and c.box.hi[1] >= lo[1] - 0.01:
                    members.add(c.path)
                    for i in range(3):
                        lo[i] = min(lo[i], c.box.lo[i])
                        hi[i] = max(hi[i], c.box.hi[i])
                    changed = True
        return Box(tuple(lo), tuple(hi)), members

    def obstacles(self, box: Box, exclude=()):
        """Colliders (not floor) overlapping ``box``."""
        hits = []
        for c in self.colliders:
            if c.box.hi[2] <= FLOOR_MAX_Z:
                continue
            if any(c.path == e or c.path.startswith(e + "/") for e in exclude):
                continue
            if c.overlaps(box):
                hits.append(c)
        return hits


# ---------------------------------------------------------------------- task frame
class Frame:
    """USD world -> task coordinates: metres, Z up (scene_rot / scene_scale of the task), the floor at z 0 (scene_pos)."""

    def __init__(self, meters_per_unit: float, up_axis: str, z0: float = 0.0):
        self.s, self.yup, self.z0 = float(meters_per_unit or 1.0), up_axis == "Y", float(z0)

    def pts(self, p) -> np.ndarray:
        p = np.asarray(p, dtype=np.float64) * self.s
        if self.yup:  # rotation +90 deg about x (scene_rot of the task): (x, y, z) -> (x, -z, y)
            p = np.stack([p[..., 0], -p[..., 2], p[..., 1]], axis=-1)
        if self.z0:
            p = p - np.array([0.0, 0.0, self.z0])
        return p

    def dir(self, d) -> np.ndarray:
        d = np.asarray(d, dtype=np.float64)
        return np.stack([d[..., 0], -d[..., 2], d[..., 1]], axis=-1) if self.yup else d

    def box(self, lo, hi):
        c = self.pts(np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]))
        return c.min(axis=0), c.max(axis=0)

    def yaw(self, yaw: float) -> float:
        return yaw  # yaw_of() already measures the heading in task coordinates


# ---------------------------------------------------------------------- geometry
INFINITE = 1e4  # [m] half size of an infinite plane collider
_BOX_FACES = np.array([[0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4],
                       [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]])


def _box_tris(lo, hi) -> np.ndarray:
    c = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])], dtype=np.float64)
    return c[_BOX_FACES]


def _axis_frame(ax):
    """Columns of the local (a, b, axis) frame for USD axis tokens."""
    return {"X": [1, 2, 0], "Y": [2, 0, 1], "Z": [0, 1, 2]}[ax or "Z"]


def _prism_tris(r_bot, r_top, h, ax, n=16, z_bot=None) -> np.ndarray:
    """Cylinder / cone (r_top 0) of height h centred on the origin along axis ``ax``, n-gon."""
    z0 = -h / 2 if z_bot is None else z_bot
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = lambda r, z: np.stack([r * np.cos(a), r * np.sin(a), np.full(n, z)], axis=-1)  # noqa: E731
    b, t = ring(r_bot, z0), ring(r_top, z0 + h)
    cb, ct = np.array([0, 0, z0]), np.array([0, 0, z0 + h])
    tris = []
    for i in range(n):
        j = (i + 1) % n
        tris += [[b[i], b[j], t[j]], [b[i], t[j], t[i]], [cb, b[j], b[i]], [ct, t[i], t[j]]]
    tris = np.array(tris)
    return tris[..., np.argsort(_axis_frame(ax))]  # (a, b, axis) -> (x, y, z)


def _sphere_tris(r, n=12) -> np.ndarray:
    th = np.linspace(0, math.pi, n // 2 + 1)
    ph = np.linspace(0, 2 * math.pi, n, endpoint=False)
    p = lambda i, j: r * np.array([math.sin(th[i]) * math.cos(ph[j % n]), math.sin(th[i]) * math.sin(ph[j % n]), math.cos(th[i])])  # noqa: E731
    tris = []
    for i in range(len(th) - 1):
        for j in range(n):
            tris += [[p(i, j), p(i + 1, j), p(i + 1, j + 1)], [p(i, j), p(i + 1, j + 1), p(i, j + 1)]]
    return np.array(tris)


def _attr(prim, name, default):
    v = prim.GetAttribute(name).Get()
    return default if v is None else v


def local_triangles(prim) -> np.ndarray | None:
    """Triangles (N, 3, 3) of a gprim in its own space: meshes (fan-triangulated), implicit shapes tessellated."""
    if prim.IsA(UsdGeom.Mesh):
        pts = prim.GetAttribute("points").Get()
        counts = prim.GetAttribute("faceVertexCounts").Get()
        idx = prim.GetAttribute("faceVertexIndices").Get()
        if not pts or not counts or not idx:
            return None
        p = np.asarray(pts, dtype=np.float64)
        counts, idx = np.asarray(counts), np.asarray(idx)
        if len(idx) != counts.sum() or (len(idx) and idx.max() >= len(p)):
            return None  # broken topology
        if (counts == 3).all():
            return p[idx.reshape(-1, 3)]
        starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
        tris = [(idx[s], idx[s + k], idx[s + k + 1]) for s, n in zip(starts, counts) for k in range(1, n - 1)]
        return p[np.asarray(tris)] if tris else None
    if prim.IsA(UsdGeom.Cube):
        h = _attr(prim, "size", 2.0) / 2
        return _box_tris((-h, -h, -h), (h, h, h))
    if prim.IsA(UsdGeom.Sphere):
        return _sphere_tris(_attr(prim, "radius", 1.0))
    if prim.IsA(UsdGeom.Capsule):
        r, h = _attr(prim, "radius", 0.5), _attr(prim, "height", 1.0)
        return _prism_tris(r, r, h + 2 * r, _attr(prim, "axis", "Z"))
    if prim.IsA(UsdGeom.Cylinder):
        r = _attr(prim, "radius", 1.0)
        return _prism_tris(r, r, _attr(prim, "height", 2.0), _attr(prim, "axis", "Z"))
    if prim.IsA(UsdGeom.Cone):
        return _prism_tris(_attr(prim, "radius", 1.0), 0.0, _attr(prim, "height", 2.0), _attr(prim, "axis", "Z"))
    if prim.IsA(UsdGeom.Plane):
        w, l = _attr(prim, "width", 2.0) / 2, _attr(prim, "length", 2.0) / 2
        q = np.array([[-w, -l, 0], [w, -l, 0], [w, l, 0], [-w, l, 0]], dtype=np.float64)[:, np.argsort(_axis_frame(_attr(prim, "axis", "Z")))]
        return q[[[0, 1, 2], [0, 2, 3]]]
    return None


def _xform(tris, m) -> np.ndarray:
    """Apply a Gf.Matrix4d (row-vector convention) to points (..., 3)."""
    m = np.array(m, dtype=np.float64)
    return tris @ m[:3, :3] + m[3, :3]


def _hull_tris(pts) -> np.ndarray | None:
    try:
        from scipy.spatial import ConvexHull

        p = np.unique(np.round(pts.reshape(-1, 3), 6), axis=0)
        return p[ConvexHull(p).simplices] if len(p) >= 4 else None
    except Exception:  # noqa: BLE001  (flat / degenerate: keep the triangles; no scipy)
        return None


def collision_triangles(prim, local, m, dynamic) -> np.ndarray:
    """World triangles of what PhysX collides with: the mesh approximation of physics:approximation."""
    approx = str(prim.GetAttribute("physics:approximation").Get() or "none") if prim.IsA(UsdGeom.Mesh) else "exact"
    if approx == "none" and dynamic:
        approx = "convexHull"  # PhysX: no triangle meshes on dynamic bodies
    if approx == "boundingCube":
        return _xform(_box_tris(local.reshape(-1, 3).min(axis=0), local.reshape(-1, 3).max(axis=0)), m)
    if approx == "boundingSphere":
        p = local.reshape(-1, 3)
        c = (p.min(axis=0) + p.max(axis=0)) / 2
        return _xform(_sphere_tris(float(np.linalg.norm(p - c, axis=1).max())) + c, m)
    world = _xform(local, m)
    if approx in ("convexHull", "meshSimplification") or (approx == "convexDecomposition" and dynamic):
        hull = _hull_tris(world)
        if hull is not None:
            return hull
    return world


def _world_triangles(prim, xform_cache):
    """World triangles of a gprim (USD units), None if it has no geometry."""
    t = local_triangles(prim)
    return None if t is None or not len(t) else _xform(t, xform_cache.GetLocalToWorldTransform(prim))


def iter_gprims(root, xc, time=Usd.TimeCode.Default(), visible_only=False, want=None):
    """(prim, local-to-world Gf.Matrix4d) of every gprim below ``root``, instance proxies included, PointInstancer
    prototypes expanded per instance (their own place is not geometry). ``want(prim)``: filter; ``visible_only``:
    skip invisible and guide / proxy purpose subtrees."""
    it = iter(Usd.PrimRange(root, Usd.TraverseInstanceProxies()))
    for prim in it:
        if visible_only and prim.IsA(UsdGeom.Imageable):
            img = UsdGeom.Imageable(prim)
            if img.ComputeVisibility(time) == UsdGeom.Tokens.invisible or img.ComputePurpose() in (UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy):
                it.PruneChildren()
                continue
        if prim.IsA(UsdGeom.PointInstancer):
            it.PruneChildren()
            yield from _instances(UsdGeom.PointInstancer(prim), xc, time, visible_only, want)
            continue
        if prim.IsA(UsdGeom.Gprim) and (want is None or want(prim)):
            yield prim, xc.GetLocalToWorldTransform(prim)


def _instances(pi, xc, time, visible_only, want):
    try:
        xfs = pi.ComputeInstanceTransformsAtTime(time, time)
    except Exception:  # noqa: BLE001
        return
    idx = pi.GetProtoIndicesAttr().Get(time)
    protos = pi.GetPrototypesRel().GetTargets()
    if not xfs or idx is None or not protos:
        return
    stage, w_pi = pi.GetPrim().GetStage(), xc.GetLocalToWorldTransform(pi.GetPrim())
    for k, path in enumerate(protos):
        proto = stage.GetPrimAtPath(path)
        if not proto:
            continue
        inv_parent = xc.GetLocalToWorldTransform(proto.GetParent()).GetInverse()
        parts = [(p, m * inv_parent) for p, m in iter_gprims(proto, xc, time, visible_only, want)]  # in the instance
        for i in np.where(np.asarray(idx) == k)[0]:
            for p, rel in parts:
                yield p, rel * Gf.Matrix4d(xfs[int(i)]) * w_pi


def yaw_of(prim, xform_cache, frame: Frame | None = None) -> float:
    m = xform_cache.GetLocalToWorldTransform(prim)
    x = np.array(m.TransformDir(Gf.Vec3d(1, 0, 0)))
    if frame is not None:
        x = frame.dir(x)
    return math.atan2(x[1], x[0])


def _floor_height(colliders, visuals) -> tuple:
    """Height of the floor in task coordinates (before the shift): (z, source). The lowest level with a large upward
    facing horizontal area (>= 2 m^2 and >= 25 % of the largest): colliders first, else the visible geometry.
    0 when such a level is near 0 already."""
    for src, sets in (("colliders", [c.tris for c in colliders if c.tris is not None and not c.infinite]), ("visual", visuals)):
        planes = [c.box.lo[2] for c in colliders if c.infinite] if src == "colliders" else []
        zs, areas = [], []
        for t in sets:
            if t is None or not len(t):
                continue
            n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
            a = 0.5 * np.linalg.norm(n, axis=1)
            up = (n[:, 2] > 0.95 * 2 * np.maximum(a, 1e-12)) & (a > 0)
            if src == "visual":  # one-sided visual floors may face either way
                up = (np.abs(n[:, 2]) > 0.95 * 2 * np.maximum(a, 1e-12)) & (a > 0)
            zs.append(t[up, :, 2].mean(axis=1))
            areas.append(a[up])
        if not zs and not planes:
            continue
        z = np.concatenate(zs) if zs else np.zeros(0)
        a = np.concatenate(areas) if areas else np.zeros(0)
        z, a = np.concatenate([z, planes]), np.concatenate([a, [1e6] * len(planes)])
        sel = (z > -50) & (z < 50)
        z, a = z[sel], a[sel]
        if not len(z):
            continue
        bins = np.round(z / 0.02).astype(np.int64)
        u, inv = np.unique(bins, return_inverse=True)
        tot = np.bincount(inv, weights=a)
        tot = np.array([tot[i] + (tot[i - 1] if i and u[i - 1] == u[i] - 1 else 0) + (tot[i + 1] if i + 1 < len(u) and u[i + 1] == u[i] + 1 else 0)
                        for i in range(len(u))])  # +- one bin (slightly uneven floors)
        big = (tot >= 2.0) & (tot >= 0.25 * tot.max())
        if not big.any():
            continue
        levels = u[big] * 0.02
        if ((levels >= -0.1) & (levels <= FLOOR_MAX_Z)).any():
            return 0.0, src
        lowest = int(u[big][0])
        own = np.bincount(inv, weights=a)  # the bin with the most area of that level (not a carpet on it)
        cand = [i for i in range(len(u)) if abs(int(u[i]) - lowest) <= 1]
        best = int(u[max(cand, key=lambda i: own[i])])
        near = bins == best
        return float(np.average(z[near], weights=a[near])), src
    return 0.0, None


def analyze(usd_path: str, visuals: bool = True) -> SceneInfo:
    """Scene analysis; all boxes / triangles in task coordinates (metres, Z up, floor at z 0, see Frame)."""
    usd_path = os.path.abspath(os.path.expanduser(usd_path))
    stage = Usd.Stage.Open(usd_path)
    if stage is None:
        raise RuntimeError(f"cannot open {usd_path}")
    root = stage.GetDefaultPrim()
    roots = [root] if root else [p for p in stage.GetPseudoRoot().GetChildren() if p.IsActive() and p.IsDefined() and not p.IsAbstract()]
    if not roots:
        raise RuntimeError(f"{usd_path} has no prims")
    info = SceneInfo(usd_path=usd_path, root=str(roots[0].GetPath()) if len(roots) == 1 else "",
                     meters_per_unit=UsdGeom.GetStageMetersPerUnit(stage), up_axis=str(UsdGeom.GetStageUpAxis(stage)))
    info.default_prim = bool(root)
    info.root_prims = [str(r.GetPath()) for r in roots]
    info.stage = stage
    frame = Frame(info.meters_per_unit, info.up_axis)
    xc = UsdGeom.XformCache()
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"], useExtentsHint=True)
    bc_vis = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"], useExtentsHint=True)

    def tbox(r):  # Gf.Range3d (USD world) -> task Box
        lo, hi = frame.box(r.GetMin(), r.GetMax())
        return Box(tuple(lo), tuple(hi))

    def tris_box(t):
        p = t.reshape(-1, 3)
        return Box(tuple(p.min(axis=0)), tuple(p.max(axis=0)))

    art_roots, rigid, markers = [], [], []
    for top in roots:
        for prim in Usd.PrimRange(top, Usd.TraverseInstanceProxies()):
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                art_roots.append(str(prim.GetPath()))
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                rigid.append(prim)
            if prim.IsA(UsdPhysics.Scene):
                info.physics_scenes.append(str(prim.GetPath()))
            if prim.IsA(UsdGeom.Camera):
                info.cameras.append(str(prim.GetPath()))
            if prim.HasAPI(UsdLux.LightAPI) or "Light" in prim.GetTypeName():
                info.lights += 1
            if prim.GetName() in ("RobotBase", "TargetZone"):
                markers.append(prim)
    info.articulations = art_roots

    for prim in rigid:
        p = str(prim.GetPath())
        box = bc_vis.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            box = bc.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            continue
        mass = UsdPhysics.MassAPI(prim).GetMassAttr().Get() if prim.HasAPI(UsdPhysics.MassAPI) else None
        info.bodies.append(Body(
            path=p, box=tbox(box), mass=mass or None,
            kinematic=bool(prim.GetAttribute("physics:kinematicEnabled").Get()),
            in_articulation=any(p == a or p.startswith(a + "/") for a in art_roots)))

    def has_collision(prim):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            return False
        return prim.GetAttribute("physics:collisionEnabled").Get() is not False

    seen = set()
    for top in roots:
        for prim, m in iter_gprims(top, xc, want=has_collision):
            p = str(prim.GetPath())
            body = info.body_of(p)
            dyn = body is not None and not body.kinematic and not body.in_articulation
            in_art = any(p.startswith(a + "/") or p == a for a in art_roots)
            bpath = body.path if body else (p if in_art else None)
            if prim.IsA(UsdGeom.Plane) and _is_horizontal_plane(prim, m, frame):  # PhysX: an infinite plane
                z = float(frame.pts(np.array(m.ExtractTranslation()))[2])
                info.colliders.append(Collider(path=p, box=Box((-INFINITE, -INFINITE, z), (INFINITE, INFINITE, z)),
                                               body=bpath, dynamic=dyn, infinite=True))
                continue
            local = local_triangles(prim)
            if local is None or not len(local):
                continue
            t = frame.pts(collision_triangles(prim, local, m, dyn))
            key = (p, round(float(t[0, 0, 0]), 4), round(float(t[0, 0, 1]), 4))
            if key in seen:  # the same prim reached twice (instancer prototypes outside the instancer)
                continue
            seen.add(key)
            info.colliders.append(Collider(path=p, box=tris_box(t), body=bpath, dynamic=dyn, tris=t))

    vis = []
    if visuals:  # visible geometry (task coordinates): floors of scenes without colliders, visual-only obstacles
        for top in roots:
            for prim, m in iter_gprims(top, xc, visible_only=True):
                lt = local_triangles(prim)
                if lt is not None and len(lt):
                    vis.append((prim, frame.pts(_xform(lt, m))))
    z0, info.floor_source = _floor_height(info.colliders, [t for _, t in vis])
    if z0:  # the task shifts the scene down by z0 (SPEC scene_pos): the floor at z 0
        frame.z0 = z0
        for c in info.colliders:
            c.box = Box((c.box.lo[0], c.box.lo[1], c.box.lo[2] - z0), (c.box.hi[0], c.box.hi[1], c.box.hi[2] - z0))
            if c.tris is not None:
                c.tris = c.tris - np.array([0.0, 0.0, z0])
        for b in info.bodies:
            b.box = Box((b.box.lo[0], b.box.lo[1], b.box.lo[2] - z0), (b.box.hi[0], b.box.hi[1], b.box.hi[2] - z0))
        vis = [(p, t - np.array([0.0, 0.0, z0])) for p, t in vis]
    info.floor_z, info.frame, info.visuals = z0, frame, vis

    for prim in markers:
        r = bc.ComputeWorldBound(prim).ComputeAlignedRange()
        t = xc.GetLocalToWorldTransform(prim).ExtractTranslation()
        box = tbox(r) if not r.IsEmpty() else Box(tuple(frame.pts(np.array(t))), tuple(frame.pts(np.array(t))))
        info.markers[prim.GetName()] = (box, yaw_of(prim, xc, frame))

    for c in info.colliders:
        if c.infinite:
            info.has_floor = info.has_floor or abs(c.box.hi[2]) <= 0.1
            continue
        t = c.tris
        low = (np.abs(t[:, :, 2]) <= 0.1).all(axis=1)
        tl = t[low]
        if len(tl) and 0.5 * np.abs(np.cross(tl[:, 1, :2] - tl[:, 0, :2], tl[:, 2, :2] - tl[:, 0, :2])).sum() >= 2.0:
            info.has_floor = True

    rs = [bc_vis.ComputeWorldBound(r).ComputeAlignedRange() for r in roots]
    rs = [r for r in rs if not r.IsEmpty()]
    if rs:
        lo, hi = np.min([frame.box(r.GetMin(), r.GetMax())[0] for r in rs], axis=0), np.max([frame.box(r.GetMin(), r.GetMax())[1] for r in rs], axis=0)
        info.bounds = Box(tuple(lo), tuple(hi))
    info.missing = _missing_assets(stage)
    return info


def _is_horizontal_plane(prim, m, frame: Frame) -> bool:
    ax = prim.GetAttribute("axis").Get() or "Z"
    n = frame.dir(np.array(m.TransformDir(Gf.Vec3d(*{"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1)}[ax]))))
    return float(np.linalg.norm(n)) > 1e-12 and abs(n[2]) / float(np.linalg.norm(n)) > 0.999


def _missing_assets(stage) -> list:
    """Asset paths that could not be opened (missing referenced furniture etc.), sorted, unique."""
    out = set()
    try:
        errs = stage.GetCompositionErrors()
    except Exception:  # noqa: BLE001  (older USD)
        return []
    for e in errs:
        msg = str(e)
        if "Could not open asset" in msg or "InvalidAssetPath" in str(getattr(e, "errorType", "")):
            m = re.search(r"@([^@]+)@", msg)
            out.add(m.group(1) if m else msg.split("\n")[0][:200])
    return sorted(out)


def report(info: SceneInfo) -> str:
    lines = [f"USD: {info.usd_path}",
             f"  default prim {info.root}, metersPerUnit {info.meters_per_unit}, upAxis {info.up_axis}, bounds {info.bounds}",
             f"  {len(info.colliders)} colliders, {len(info.bodies)} rigid bodies, {len(info.articulations)} articulations, "
             f"{info.lights} lights, floor collider: {'yes' if info.has_floor else 'NO (a ground plane will be added)'}"]
    if info.floor_z:
        lines.append(f"  floor at {info.floor_z:.3f} m in the USD: the task moves the scene by {-info.floor_z:.3f} m (floor on z 0); "
                     "all coordinates here are after the move")
    if info.floor_source == "visual":
        lines.append("  ! the floor was found in the visible geometry only (no floor collider)")
    if not info.default_prim:
        lines.append(f"  no defaultPrim: the task references the root prims {', '.join(info.root_prims)}")
    if info.missing:
        lines.append(f"  ! {len(info.missing)} referenced assets cannot be opened (missing from the scene), e.g. {info.missing[0]}")
    if info.physics_scenes:
        lines.append(f"  physics scenes (deactivated in the task): {', '.join(info.physics_scenes)}")
    if info.cameras:
        lines.append(f"  cameras (kept, unused): {len(info.cameras)}")
    g = info.graspables()
    lines.append(f"  graspable objects (free rigid body, <= {GRASPABLE_MAX_MASS} kg, <= {GRASPABLE_MAX_SIZE} m): {len(g)}")
    for b in g:
        lines.append(f"    {info.rel(b.path):45s} mass {b.mass if b.mass is not None else '?'} kg  {b.box}")
    heavy = [b for b in info.bodies if not b.graspable and not b.in_articulation and not b.kinematic]
    if heavy:
        lines.append(f"  other free rigid bodies (furniture etc.): {len(heavy)}")
        for b in heavy[:12]:
            lines.append(f"    {info.rel(b.path):45s} mass {b.mass if b.mass is not None else '?'} kg  {b.box}")
    for name, (box, yaw) in info.markers.items():
        lines.append(f"  marker {name}: {box}, yaw {math.degrees(yaw):.0f} deg")
    return "\n".join(lines)
