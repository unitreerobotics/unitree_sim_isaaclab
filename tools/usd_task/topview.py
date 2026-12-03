# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Top view of a USD scene and recommended robot standing poses (pxr + numpy + OpenCV, no simulator).

    python tools/usd_task/topview.py --usd ~/scenes/kitchen/scene.usda --out /tmp/topview

Writes to --out:
  top.png    top view of the visible geometry below --cut-z (material / texture colors, walls drawn dark)
  masks.png  R: obstacles near the floor (base band), G: obstacles at body height, B: floor
  surf.png   height of horizontal work surfaces in cm (0: none)
  meta.json  image geometry (origin, resolution), robot footprints / lift ranges, RobotBase marker and the
             recommended standing poses (candidates)

All coordinates are task coordinates: metres, Z up (the scene's units / up axis converted as the task does).
Pixel (u, v) of every image is world (x0 + (u + 0.5) * res, y1 - (v + 0.5) * res).

Candidates ("best standing poses", generic for any scene): every straight edge of a horizontal work surface
(collider top 0.5 .. 1.45 m: tables, counters, shelves) is a place to work at. For each robot kind the robot stands
facing the edge at the distance of its reference task; the pose is valid when the base footprint (near the floor)
and the upper body footprint (body height) are free of colliders and on the floor (else it backs off up to 15 cm).
Score: work height reachable with the lift column, usable surface depth in front, free space around the robot,
graspable objects within reach, room for the arms. Arm room (the arms must not hit anything): beside the arms (from
the body to the edge, +-0.5 m, around the work height) nothing; over the surface (0.4 m deep, +-0.4 m, up to 0.45 m
above it) at least 90 % free - graspable objects do not count. Open floor spots (the only proposals without work
surfaces) are searched where the scene is, not on the empty ground around it: in rooms enclosed by walls, else on
floor covered by the scene's visible geometry; they are spread over the rooms and face the most open direction.
A plane collider counts as an infinite floor (PhysX); referenced assets that cannot be opened are reported.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import cv2
import numpy as np
from pxr import Sdf, Usd, UsdGeom, UsdShade

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, REPO)

from tools.create_usd_task import KIND, PROFILES  # noqa: E402
from tools.usd_task.analyze import FLOOR_MAX_Z, INFINITE, Frame, analyze  # noqa: E402,F401

VERSION = 4  # 4: hands_clear (2026-11-25)
REF_SURFACE_Z = 0.79  # [m] table top of the reference tasks (robot joints / edge distances fit this height)
LOW_Z, HIGH_Z = 0.35, 1.8  # [m] obstacle bands: base (floor .. LOW_Z), body (LOW_Z .. HIGH_Z)
SURF_LO, SURF_HI = 0.5, 1.45  # [m] work surface heights considered
MARGIN = 0.02  # [m] clearance of the footprints
HANDS_MARGIN = 0.03  # [m] clearance around the hands of a robot as it appears (KIND[kind]["hands"])
BACKOFF = (0.0, 0.05, 0.10, 0.15)  # [m] tried when the pose at the edge distance collides
HANDS_BACKOFF = (0.20, 0.25)  # [m] further, when only the hands collide as the robot appears (they reach past the edge)
BACK_PENALTY = 0.5  # [m] the score falls linearly to 0 at this much back-off
REACH = 0.45  # [m] surface depth in front of the edge that counts as workspace
# arm room (the arms must not hit anything): occupancy in height slabs of SLAB m (0 .. N_SLABS * SLAB) of all
# colliders except graspable objects (the arms reach for those)
SLAB, N_SLABS = 0.05, 36
# beside the arms: robot frame x from ARM_X0 to the surface edge (- ARM_EDGE_GAP), y +-ARM_HALF_WIDTH (elbows),
# from ARM_BELOW under to ARM_ABOVE over the work height: must be free (walls / cabinet sides next to the robot)
ARM_X0, ARM_EDGE_GAP, ARM_HALF_WIDTH, ARM_BELOW, ARM_ABOVE = -0.10, 0.04, 0.50, 0.10, 0.55
# over the work surface: OVER_DEPTH from the edge, y +-OVER_HALF_WIDTH, from the slab above the surface up to
# OVER_ABOVE: at least OVER_FREE_MIN of it free (wall cabinets, appliances, big items on the counter)
OVER_DEPTH, OVER_HALF_WIDTH, OVER_ABOVE, OVER_FREE_MIN = 0.40, 0.40, 0.45, 0.90
SURF_EPS = 0.011  # [m] a surface's own faces may sit this much above it (float rounding, surf.png in cm)
SAME_LEVEL = 0.08  # [m] a surface up to this much above the work height is the same work surface (counter by a sink)
MAX_PX = 1800  # image size limit (longest side)
VISUAL_FLOOR_Z = 0.10  # [m] visible geometry without a collider below this (carpets, decals) is walked on


# ------------------------------------------------------------------------------------------------ geometry
class Grid:
    def __init__(self, x0, y0, x1, y1, res):
        self.res = res
        self.x0, self.y1 = x0, y1
        self.w = max(1, int(math.ceil((x1 - x0) / res)))
        self.h = max(1, int(math.ceil((y1 - y0) / res)))

    def px(self, xy: np.ndarray) -> np.ndarray:
        """World xy (..., 2) -> pixel (u, v) as float."""
        xy = np.asarray(xy, dtype=np.float64)
        return np.stack([(xy[..., 0] - self.x0) / self.res - 0.5, (self.y1 - xy[..., 1]) / self.res - 0.5], axis=-1)

    def ipx(self, xy) -> np.ndarray:
        return np.round(self.px(xy)).astype(np.int64)

    def fixed(self, tris_xy: np.ndarray) -> np.ndarray:
        """Triangles (N, 3, 2) world -> int32 pixel coordinates with 2 fractional bits (cv2 shift=2)."""
        return np.round((self.px(tris_xy) + 0.5) * 4.0 - 0.5).astype(np.int32)

    def clip(self, p):
        """Point with x, y clipped to the image area (+ 1 m)."""
        x1, y0 = self.x0 + self.w * self.res, self.y1 - self.h * self.res
        return np.array([min(max(p[0], self.x0 - 1.0), x1 + 1.0), min(max(p[1], y0 - 1.0), self.y1 + 1.0), p[2]])

    def meta(self):
        return {"origin": [round(self.x0, 4), round(self.y1, 4)], "res": self.res, "width": self.w, "height": self.h}


def _split_small(tris_px):
    """Triangles (fixed point px, shift 2) within 2 x 2 pixels: (mask, their vertex pixels (n, 3, 2))."""
    q = np.rint(tris_px / 4.0).astype(np.int64)
    small = (q.max(axis=1) - q.min(axis=1) <= 1).all(axis=1)
    return small, q[small]


def _vertex_px(q, shape):
    v = q.reshape(-1, 2)
    ok = (v[:, 0] >= 0) & (v[:, 0] < shape[1]) & (v[:, 1] >= 0) & (v[:, 1] < shape[0])
    return v, ok


def _fill(img, tris_px, value, outline=True):
    """Fill triangles (with their outline: vertical faces project to lines). Triangles within 2 x 2 pixels (dense
    meshes) set the pixels of their corners at once - drawing millions one by one is slow."""
    if not len(tris_px):
        return
    tris_px = np.asarray(tris_px, dtype=np.int32)
    small, q = _split_small(tris_px)
    if small.any():
        v, ok = _vertex_px(q, img.shape)
        img[v[ok, 1], v[ok, 0]] = value
        tris_px = tris_px[~small]
    for t in tris_px:
        cv2.fillConvexPoly(img, t, value, cv2.LINE_8, 2)
    if outline and len(tris_px):
        cv2.polylines(img, list(tris_px), True, value, 1, cv2.LINE_8, 2)


# ------------------------------------------------------------------------------------------------ colors
_tex_cache: dict = {}


def _texture_color(asset):
    path = getattr(asset, "resolvedPath", "") or getattr(asset, "path", "")
    if not path or not os.path.isfile(path):
        return None
    if path not in _tex_cache:
        img = None
        for flag in (cv2.IMREAD_REDUCED_COLOR_8, cv2.IMREAD_COLOR):  # reduced read fails on images < 8 px
            try:
                img = cv2.imread(path, flag)
            except cv2.error:
                img = None
            if img is not None and img.size:
                break
        _tex_cache[path] = None if img is None or not img.size else img.reshape(-1, 3).mean(axis=0)[::-1] / 255.0
    return _tex_cache[path]


def _srgb(c):
    return np.clip(np.asarray(c, dtype=np.float64), 0, 1) ** (1 / 2.2)


def _sources(inp):
    try:
        srcs = inp.GetConnectedSources()[0]
        return [s.source.GetPrim() for s in srcs]
    except Exception:
        try:
            r = inp.GetConnectedSource()
            return [r[0].GetPrim()] if r else []
        except Exception:
            return []


def _shader_color(prim, depth=0):
    """Diffuse color of a shader prim (UsdPreviewSurface, OmniPBR, UsdUVTexture, ...), sRGB 0..1, or None."""
    if depth > 3 or not prim:
        return None
    shader = UsdShade.Shader(prim)
    keys = ("diffuse", "albedo", "basecolor", "base_color", "file", "rgb")
    for inp in shader.GetInputs():
        n = inp.GetBaseName().lower()
        if not any(k in n for k in keys):
            continue
        for src in _sources(inp):
            c = _shader_color(src, depth + 1)
            if c is not None:
                return c
        v = inp.Get()
        if isinstance(v, Sdf.AssetPath):
            c = _texture_color(v)
            if c is not None:
                return c
        elif v is not None and hasattr(v, "__len__") and len(v) == 3 and depth == 0 and "file" not in n:
            return _srgb(list(v))
    return None


_mat_cache: dict = {}


def mesh_color(prim):
    """Base color of a mesh (sRGB 0..1); only used for the picture, so any failure gives grey."""
    try:
        return _mesh_color(prim)
    except Exception as e:  # noqa: BLE001
        print(f"[topview] no color for {prim.GetPath()}: {e}", flush=True)
        return np.array([0.72, 0.72, 0.72])


def _mesh_color(prim):
    try:
        mat = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
    except Exception:
        mat = None
    if mat:
        key = str(mat.GetPath())
        if key not in _mat_cache:
            c = None
            for ctx in ("", "mdl"):
                try:
                    src = mat.ComputeSurfaceSource([ctx])[0]
                except Exception:
                    try:
                        src = mat.ComputeSurfaceSource(ctx)[0]
                    except Exception:
                        src = None
                if src:
                    c = _shader_color(src.GetPrim())
                    if c is not None:
                        break
            _mat_cache[key] = c
        if _mat_cache[key] is not None:
            return _mat_cache[key]
    pv = UsdGeom.PrimvarsAPI(prim).GetPrimvar("displayColor")
    if pv and pv.Get():
        return _srgb(np.mean(np.asarray(pv.Get(), dtype=np.float64).reshape(-1, 3), axis=0))
    return np.array([0.72, 0.72, 0.72])


# ------------------------------------------------------------------------------------------------ maps
class Maps:
    """Obstacle / floor / work surface rasters of a scene: its colliders, plus visible geometry without a collider
    (the robot must not stand in it either; in a scene without any collider it is all there is)."""

    def __init__(self, info, grid: Grid):
        self.info, self.g = info, grid
        h, w = grid.h, grid.w
        self.low = np.zeros((h, w), np.uint8)
        self.high = np.zeros((h, w), np.uint8)
        self.floor = np.zeros((h, w), np.uint8)
        self._surf_tris = []  # (zmean, triangle px)
        slabs = [[] for _ in range(N_SLABS)]  # per height slab: triangles (px) of non-graspable colliders
        obj_slabs = [[] for _ in range(N_SLABS)]  # the same for the graspable objects
        solid = 0
        for c in info.colliders:
            if c.infinite:  # PhysX plane: floor everywhere
                if -0.1 <= c.box.hi[2] <= FLOOR_MAX_Z:
                    self.floor[:] = 255
                continue
            b = info.body(c.body) if c.body else None
            solid += self._add(c.tris, slabs, graspable=bool(b and b.graspable), obj_slabs=obj_slabs)
        self.occ = self._occ(slabs)  # arm room: the arms reach for the graspable objects, they are no obstacles
        self.occ_objects = self._occ(obj_slabs)  # ... but the robot must not appear inside them (hands_clear)
        # visible geometry without a collider (coverage of its footprint by collider occupancy at its heights < 50 %)
        self.visual_only = []
        self.no_colliders = solid == 0
        extra = [[] for _ in range(N_SLABS)]
        collider_paths = {c.path for c in info.colliders}
        for prim, t in info.visuals:
            if str(prim.GetPath()) in collider_paths:  # the visible mesh collides itself
                continue
            zmin, zmax = t[:, :, 2].min(axis=1), t[:, :, 2].max(axis=1)
            sel = (zmax > VISUAL_FLOOR_Z) & (zmin < HIGH_Z)  # carpets, decals, ceilings are no obstacles
            if not sel.any():
                continue
            t = t[sel]
            if not self.no_colliders and self._covered(t) >= 0.5:
                continue
            self.visual_only.append(str(prim.GetPath()))
            self._add(t, extra, graspable=False, surfaces=self.no_colliders, floor=False)
        if self.visual_only:
            self.occ |= self._occ(extra)
        surf = np.zeros((h, w), np.float32)
        for z, p in sorted(self._surf_tris, key=lambda e: e[0]):  # highest surface wins
            cv2.fillConvexPoly(surf, p, float(z), cv2.LINE_8, 2)
        self.surf = surf
        if not info.has_floor:  # a ground plane is added to the task
            self.floor[:] = 255
        free = ((self.low == 0) & (self.high == 0)).astype(np.uint8)
        self.clear = cv2.distanceTransform(free, cv2.DIST_L2, 5) * grid.res  # [m] distance to the next obstacle

    def _add(self, t, slabs, graspable=False, surfaces=True, floor=True, obj_slabs=None) -> int:
        """Rasterize triangles (task coordinates) into the layers; returns the number of solid (non-floor) ones."""
        if t is None or not len(t):
            return 0
        grid = self.g
        zmin, zmax = t[:, :, 2].min(axis=1), t[:, :, 2].max(axis=1)
        px = grid.fixed(t[:, :, :2])
        if floor:
            fl = (zmax <= FLOOR_MAX_Z) & (zmin >= -0.1)
            _fill(self.floor, px[fl], 255, outline=False)
        solid = zmax > FLOOR_MAX_Z
        _fill(self.low, px[solid & (zmin < LOW_Z)], 255)
        _fill(self.high, px[solid & (zmax > LOW_Z) & (zmin < HIGH_Z)], 255)
        top = N_SLABS * SLAB
        if graspable:
            if obj_slabs is not None:
                idx = np.where(solid & (zmax > 0.0) & (zmin < top))[0]
                s0 = (np.maximum(zmin[idx], 0.0) / SLAB).astype(np.int64)
                s1 = (np.minimum(zmax[idx], top - 1e-6) / SLAB).astype(np.int64)
                for k in range(N_SLABS):
                    m = (s0 <= k) & (s1 >= k)
                    if m.any():
                        obj_slabs[k].extend(px[idx[m]])
            return int(solid.sum())
        idx = np.where(solid & (zmax > 0.0) & (zmin < top))[0]
        s0 = (np.maximum(zmin[idx], 0.0) / SLAB).astype(np.int64)
        s1 = (np.minimum(zmax[idx], top - 1e-6) / SLAB).astype(np.int64)
        for k in range(N_SLABS):
            m = (s0 <= k) & (s1 >= k)
            if m.any():
                slabs[k].extend(px[idx[m]])
        if surfaces:
            n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
            nz = np.abs(n[:, 2]) / np.maximum(np.linalg.norm(n, axis=1), 1e-12)
            zm = t[:, :, 2].mean(axis=1)
            sel = (nz > 0.9) & (zm >= SURF_LO) & (zm <= SURF_HI)
            self._surf_tris += [(float(z), p) for z, p in zip(zm[sel], px[sel])]
        return int(solid.sum())

    def _occ(self, slabs):
        occ = np.zeros((self.g.h, self.g.w), np.int64)  # bit k: something in height slab k
        layer = np.zeros((self.g.h, self.g.w), np.uint8)
        for k, tl in enumerate(slabs):
            if tl:
                layer[:] = 0
                _fill(layer, tl, 255)
                occ |= (layer > 0).astype(np.int64) << k
        return occ

    def _covered(self, t) -> float:
        """Fraction of the footprint of triangles ``t`` that colliders occupy at the triangles' heights (+- 1 slab,
        3 cm around: collision shapes are often a little smaller than what is drawn)."""
        g = self.g
        uv = g.px(t[:, :, :2].reshape(-1, 2))
        u0, v0 = np.floor(uv.min(axis=0)).astype(int) - 4
        u1, v1 = np.ceil(uv.max(axis=0)).astype(int) + 4
        u0, v0, u1, v1 = max(u0, 0), max(v0, 0), min(u1, g.w - 1), min(v1, g.h - 1)
        if u1 < u0 or v1 < v0:
            return 1.0  # outside the view
        mask = np.zeros((v1 - v0 + 1, u1 - u0 + 1), np.uint8)
        px = g.fixed(t[:, :, :2]) - np.array([u0 * 4, v0 * 4], dtype=np.int32)
        _fill(mask, px, 1)
        n = int(mask.sum())
        if not n:
            return 1.0
        band = self.band(float(t[:, :, 2].min()) - SLAB, float(t[:, :, 2].max()) + SLAB)
        occ = ((self.occ[v0:v1 + 1, u0:u1 + 1] & band) != 0).astype(np.uint8)
        r = max(1, int(round(0.03 / g.res)))
        occ = cv2.dilate(occ, np.ones((2 * r + 1, 2 * r + 1), np.uint8))
        return float((mask & occ).sum()) / n

    # -------------------------------------------------------------- queries
    def rect_px(self, x, y, yaw, rect, margin=MARGIN):
        (a0, a1), (b0, b1) = rect
        step = self.g.res
        xs = np.arange(a0 - margin, a1 + margin + 1e-9, step)
        ys = np.arange(b0 - margin, b1 + margin + 1e-9, step)
        lx, ly = np.meshgrid(xs, ys)
        c, s = math.cos(yaw), math.sin(yaw)
        wx, wy = x + c * lx - s * ly, y + s * lx + c * ly
        uv = self.g.ipx(np.stack([wx, wy], axis=-1).reshape(-1, 2))
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < self.g.w) & (uv[:, 1] >= 0) & (uv[:, 1] < self.g.h)
        return uv[inside], float(inside.mean()) if inside.size else 0.0

    @staticmethod
    def band(z0, z1) -> int:
        """Bit mask of the height slabs overlapping [z0, z1]."""
        a = max(0, int(math.floor(z0 / SLAB)))
        b = min(N_SLABS - 1, int(math.floor(z1 / SLAB)))
        return 0 if b < a else ((1 << (b + 1)) - 1) ^ ((1 << a) - 1)

    def arm_room(self, x, y, yaw, dist, surface_z):
        """Arm room of a robot at (x, y, yaw) whose root is ``dist`` from the work surface edge in front, work height
        ``surface_z`` (None: no surface, reference height). Returns (problems, free fraction over the surface)."""
        out = []
        z = REF_SURFACE_Z if surface_z is None else surface_z
        x1 = dist - ARM_EDGE_GAP if surface_z is not None else dist + OVER_DEPTH  # no surface: room in front, too
        uv, inside = self.rect_px(x, y, yaw, ((ARM_X0, x1), (-ARM_HALF_WIDTH, ARM_HALF_WIDTH)), margin=0.0)
        if inside < 0.99 or (self.occ[uv[:, 1], uv[:, 0]] & self.band(z - ARM_BELOW, z + ARM_ABOVE)).any():
            out.append("arms")
        if surface_z is None:
            return out, 1.0
        uv, inside = self.rect_px(x, y, yaw, ((dist, dist + OVER_DEPTH), (-OVER_HALF_WIDTH, OVER_HALF_WIDTH)), margin=0.0)
        if not len(uv):
            return out + ["reach"], 0.0
        # per pixel from the slab above its own surface (a counter a little higher than a sink is not an obstacle;
        # higher horizontal faces, e.g. the bottom of a wall cabinet, are)
        zp = self.surf[uv[:, 1], uv[:, 0]].astype(np.float64)
        zp = np.where((zp > 0) & (zp <= surface_z + SAME_LEVEL), np.maximum(zp, surface_z), surface_z)
        start = np.floor((zp + SURF_EPS) / SLAB).astype(np.int64) + 1
        top = min(N_SLABS - 1, int(math.floor((surface_z + OVER_ABOVE) / SLAB)))
        mask = np.where(start <= top, ((np.int64(1) << (top + 1)) - 1) ^ ((np.int64(1) << np.minimum(start, 62)) - 1), 0)
        free = float(((self.occ[uv[:, 1], uv[:, 0]] & mask) == 0).mean()) * inside
        if free < OVER_FREE_MIN:
            out.append("reach")
        return out, free

    def hands_clear(self, x, y, yaw, kind, surface_z=None) -> bool:
        """Is the space the forearms / hands take when the robot appears (KIND[kind]["hands"], at the lift that
        ``surface_z`` gets) free of everything, the graspable objects and the surface itself included?"""
        hands = KIND[kind].get("hands")
        if hands is None:
            return True
        x0, x1, hy, z0, z1 = hands
        work = REF_SURFACE_Z if surface_z is None else surface_z
        residual = lift_for(kind, surface_z)[1] if surface_z is not None else 0.0
        zlo, zhi = work - residual + z0 - HANDS_MARGIN, work - residual + z1 + HANDS_MARGIN
        uv, inside = self.rect_px(x, y, yaw, ((x0 - HANDS_MARGIN, x1 + HANDS_MARGIN), (-hy - HANDS_MARGIN, hy + HANDS_MARGIN)),
                                  margin=0.0)
        if not len(uv):
            return True
        return not ((self.occ[uv[:, 1], uv[:, 0]] | self.occ_objects[uv[:, 1], uv[:, 0]]) & self.band(zlo, zhi)).any()

    def problems(self, x, y, yaw, kind, dist=None, surface_z=None):
        """Why a pose is not possible: [] or codes base / body / floor / arms / reach (see arm_room) / hands (the
        robot would appear with its hands in something, see hands_clear)."""
        k = KIND[kind]
        out = []
        uv, inside = self.rect_px(x, y, yaw, k["base"])
        if inside < 0.99 or self.low[uv[:, 1], uv[:, 0]].any():
            out.append("base")
        if inside >= 0.99 and (self.floor[uv[:, 1], uv[:, 0]] > 0).mean() < 0.9:
            out.append("floor")
        uv, inside = self.rect_px(x, y, yaw, k["body"])
        if inside < 0.99 or self.high[uv[:, 1], uv[:, 0]].any():
            out.append("body")
        out += self.arm_room(x, y, yaw, k["edge"] if dist is None else dist, surface_z)[0]
        if not self.hands_clear(x, y, yaw, kind, surface_z):
            out.append("hands")
        return out

    def zone(self, content=None):
        """Where open floor spots are searched (uint8 0/1): free floor in rooms enclosed by walls (free floor not
        connected to the image border), else free floor under the scene's visible geometry (``content``), else all
        free floor. Keeps the proposals in the building instead of on the empty ground plane around it."""
        walk = ((self.low == 0) & (self.high == 0) & (self.floor > 0)).astype(np.uint8)
        min_area = 2.0 / (self.g.res * self.g.res)  # 2 m^2
        n, labels = cv2.connectedComponents(walk, connectivity=4)
        border = set(np.unique(np.concatenate([labels[0], labels[-1], labels[:, 0], labels[:, -1]]))) | {0}
        inner = np.isin(labels, [i for i in range(1, n) if i not in border])
        if inner.sum() >= min_area:
            return (walk & inner).astype(np.uint8), "rooms"
        if content is not None:
            z = walk & (content > 0)
            if z.sum() >= min_area:
                return z.astype(np.uint8), "scene"
        return walk, "floor"

    def open_headings(self, zone, x, y, max_len=3.0):
        """16 headings [rad], longest free straight run from (x, y) inside ``zone`` first (0 first on ties)."""
        runs = []
        steps = np.arange(0.0, max_len, self.g.res)
        for k in range(16):
            a = k * math.pi / 8
            uv = self.g.ipx(np.stack([x + steps * math.cos(a), y + steps * math.sin(a)], axis=-1))
            ok = (uv[:, 0] >= 0) & (uv[:, 0] < self.g.w) & (uv[:, 1] >= 0) & (uv[:, 1] < self.g.h)
            ok[ok] &= zone[uv[ok, 1], uv[ok, 0]] > 0
            runs.append((-round(float(steps[np.argmin(ok)] if not ok.all() else max_len), 2), k, a))
        return [a for _, _, a in sorted(runs)]

    def clearance(self, x, y):
        u, v = self.g.ipx(np.array([x, y]))
        if 0 <= u < self.g.w and 0 <= v < self.g.h:
            return float(self.clear[v, u])
        return 0.0


def lift_for(kind, surface_z):
    """Lift joint positions that bring the work height to ``surface_z``; (joint_pos, residual height [m])."""
    k = KIND[kind]
    joints = dict(k["joints"])
    delta = surface_z - REF_SURFACE_Z
    lifts = list(k.get("lift") or [])
    left = delta
    for _ in range(2):  # spread over the joints, then give what one could not take to the others
        free = [(j, lo, hi) for j, lo, hi in lifts if lo + 1e-9 < joints[j] + left / len(lifts) < hi - 1e-9] if lifts else []
        targets = free or lifts
        if not targets or abs(left) < 1e-6:
            break
        share = left / len(targets)
        for j, lo, hi in targets:
            q = min(max(joints[j] + share, lo), hi)
            left -= q - joints[j]
            joints[j] = q
    return {j: round(v, 3) for j, v in joints.items()}, round(left, 3)


# ------------------------------------------------------------------------------------------------ candidates
def _evaluate(maps: Maps, kind, anchor, normal, surface_z, coverage, objects):
    """Pose of ``kind`` facing the edge at ``anchor`` (outward ``normal``)."""
    k = KIND[kind]
    yaw = math.atan2(-normal[1], -normal[0])
    probs = None
    for back in BACKOFF + HANDS_BACKOFF:
        if back in HANDS_BACKOFF and probs != ["hands"]:
            break  # the extra back-off only for robots that would appear with their hands in something
        x, y = anchor[0] + normal[0] * (k["edge"] + back), anchor[1] + normal[1] * (k["edge"] + back)
        probs = maps.problems(x, y, yaw, kind, k["edge"] + back, surface_z)
        if not probs:
            break
    res = {"x": round(x, 3), "y": round(y, 3), "yaw": round(math.degrees(yaw), 1), "back": back}
    if probs:
        return {**res, "ok": False, "problems": probs, "score": 0}
    joints, residual = lift_for(kind, surface_z)
    clear = maps.clearance(x, y)
    arm_free = maps.arm_room(x, y, yaw, k["edge"] + back, surface_z)[1]
    height = 1.0 if abs(residual) <= 0.05 else max(0.0, 1.0 - (abs(residual) - 0.05) / 0.2)
    room = min(1.0, max(0.0, (clear - 0.3) / 0.5))
    arms = (arm_free - OVER_FREE_MIN) / (1.0 - OVER_FREE_MIN)
    score = (0.30 * height + 0.25 * coverage + 0.15 * room + 0.10 * min(1.0, objects) + 0.20 * arms) * (1.0 - back / BACK_PENALTY)
    return {**res, "ok": True, "problems": [], "score": round(100 * score), "joint_pos": joints, "residual": residual,
            "clearance": round(clear, 2), "arm_free": round(arm_free, 2)}


def find_candidates(maps: Maps, kinds, max_candidates=24, content=None):
    g, info = maps.g, maps.info
    res = g.res
    grasp = []
    for b in info.graspables():
        grasp.append((np.array(b.box.lo) + np.array(b.box.hi)) / 2)
    mask = (maps.surf > 0).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    cands = []
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] * res * res < 0.05:
            continue
        region = (labels == i).astype(np.uint8)
        zs = maps.surf[region > 0]
        zs = zs[zs > 0]
        if not zs.size:
            continue
        cs, _ = cv2.findContours(region, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not cs:
            continue
        poly = cv2.approxPolyDP(max(cs, key=cv2.contourArea), 0.04 / res, True).reshape(-1, 2).astype(np.float64)
        world = np.stack([g.x0 + (poly[:, 0] + 0.5) * res, g.y1 - (poly[:, 1] + 0.5) * res], axis=-1)
        for j in range(len(world)):
            p0, p1 = world[j], world[(j + 1) % len(world)]
            d = p1 - p0
            length = float(np.linalg.norm(d))
            if length < 0.3:
                continue
            d /= length
            normal = None
            for nn in (np.array([d[1], -d[0]]), np.array([-d[1], d[0]])):
                u, v = g.ipx((p0 + p1) / 2 + nn * 0.06)
                if not (0 <= u < g.w and 0 <= v < g.h) or region[v, u] == 0:
                    if normal is None:
                        normal = nn
                    else:
                        normal = None  # both sides outside: a thin strip, no work surface
                        break
            if normal is None:
                continue
            ts = [length / 2] if length < 0.7 else list(np.arange(0.3, length - 0.3 + 1e-6, 0.3))
            for t in ts:
                a = p0 + d * t
                # usable surface in front of the edge: REACH deep, 0.6 m wide
                lx, ly = np.meshgrid(np.arange(0.02, REACH, res), np.arange(-0.3, 0.3, res))
                pts = a + np.outer(lx.ravel(), -normal) + np.outer(ly.ravel(), d)
                uv = g.ipx(pts)
                ok = (uv[:, 0] >= 0) & (uv[:, 0] < g.w) & (uv[:, 1] >= 0) & (uv[:, 1] < g.h)
                uv = uv[ok]
                coverage = float((region[uv[:, 1], uv[:, 0]] > 0).sum()) / max(1, lx.size)
                zz = maps.surf[uv[:, 1], uv[:, 0]]
                zz = zz[(zz > 0) & (region[uv[:, 1], uv[:, 0]] > 0)]
                surface_z = float(np.median(zz)) if zz.size else float(np.median(zs))
                objects = 0
                for o in grasp:
                    rel = o[:2] - a
                    depth, side = float(rel @ -normal), float(rel @ d)
                    if -0.05 <= depth <= 0.6 and abs(side) <= 0.4 and surface_z - 0.05 <= o[2] <= surface_z + 0.4:
                        objects += 1
                poses = {kd: _evaluate(maps, kd, a, normal, surface_z, coverage, objects) for kd in kinds}
                cands.append({"type": "surface", "anchor": [round(a[0], 3), round(a[1], 3)],
                              "normal": [round(normal[0], 3), round(normal[1], 3)], "surface_z": round(surface_z, 3),
                              "coverage": round(coverage, 2), "objects": objects, "region": int(i), "poses": poses})
    cands.sort(key=lambda c: -max(p["score"] for p in c["poses"].values()))
    kept = []
    for c in cands:  # at least 0.45 m apart
        if max(p["score"] for p in c["poses"].values()) <= 0:
            continue
        if all(math.dist(c["anchor"], k["anchor"]) >= 0.45 for k in kept):
            kept.append(c)
        if len(kept) >= max_candidates:
            break
    # open floor spots (the only proposals in a scene without work surfaces): in the rooms of the scene, spread out
    zone, maps.zone_kind = maps.zone(content)
    dist = np.minimum(cv2.distanceTransform(zone, cv2.DIST_L2, 5) * res, 100.0)  # no obstacle at all: huge values
    # rooms: the zone shrunk by 0.5 m (doors close) in pieces; first the middle of each room (largest first), then
    # more spots by free radius (capped at 1.5 m: enough for any robot) and distance to the spots so far, each
    # >= 1.5 m from the others
    rank = np.minimum(dist, 1.5)
    n_room, rooms, st, _ = cv2.connectedComponentsWithStats((dist >= 0.5).astype(np.uint8), connectivity=4)
    order = sorted(range(1, n_room), key=lambda i: -st[i, cv2.CC_STAT_AREA])
    firsts = []
    for i in order:
        m = np.where(rooms == i, dist, 0.0)
        firsts.append(np.unravel_index(int(np.argmax(m)), m.shape))
    spots = []
    for k in range(3 if kept else 8):
        while firsts and rank[firsts[0]] < 0.5:  # a room already holding a spot
            firsts.pop(0)
        if firsts:
            v, u = firsts.pop(0)
        else:
            seeds = np.ones_like(zone)
            for sp in spots:
                seeds[tuple(g.ipx(np.array(sp["anchor"]))[::-1])] = 0
            away = cv2.distanceTransform(seeds, cv2.DIST_L2, 5) * res
            v, u = np.unravel_index(int(np.argmax(np.where(rank >= 0.5, rank + 0.1 * np.minimum(away, 10.0), 0.0))), rank.shape)
        if rank[v, u] < 0.5:
            break
        d = float(dist[v, u])
        x, y = g.x0 + (u + 0.5) * res, g.y1 - (v + 0.5) * res
        cv2.circle(rank, (int(u), int(v)), int(min(max(1.5, d + 0.5), 100.0) / res), 0.0, -1)
        # the most open heading the robots fit in (no surface: arm room in front at the reference height)
        best = None
        for yaw in maps.open_headings(zone, x, y):
            probs = {kd: maps.problems(x, y, yaw, kd) for kd in kinds}
            n_ok = sum(not p for p in probs.values())
            if best is None or n_ok > best[0]:
                best = (n_ok, yaw, probs)
            if n_ok == len(kinds):
                break
        n_ok, yaw, all_probs = best
        if not n_ok:
            continue  # no robot fits here
        poses = {}
        for kd in kinds:
            probs = all_probs[kd]
            poses[kd] = {"x": round(x, 3), "y": round(y, 3), "yaw": round(math.degrees(yaw), 1), "back": 0.0,
                         "ok": not probs, "problems": probs,
                         "score": 0 if probs else round(min(40.0, 40.0 * d / 1.5)),
                         "joint_pos": dict(KIND[kd]["joints"]), "residual": 0.0, "clearance": round(d, 2)}
        spots.append({"type": "floor", "anchor": [round(x, 3), round(y, 3)],
                      "normal": [round(-math.cos(yaw), 3), round(-math.sin(yaw), 3)], "surface_z": None,
                      "coverage": 0.0, "objects": 0, "poses": poses})
    out = kept + spots
    for i, c in enumerate(out):
        c["id"] = i + 1
    return out


def scene_grid(info, res=None):
    """Image area: the boxes of the colliders and visible prims (task coordinates) + 0.5 m. Floors / ground planes
    (top at the floor) and anything 80 m or larger (terrain, sky) only when there is nothing else."""
    pts, floor_pts = [], []
    boxes = [(np.array(c.box.lo), np.array(c.box.hi)) for c in info.colliders if not c.infinite]
    boxes += [(t.reshape(-1, 3).min(axis=0), t.reshape(-1, 3).max(axis=0)) for _, t in info.visuals]
    for lo, hi in boxes:
        if hi[0] - lo[0] >= 80 or hi[1] - lo[1] >= 80:
            continue
        (floor_pts if hi[2] <= FLOOR_MAX_Z + 0.05 else pts).extend([lo[:2], hi[:2]])
    if not pts:  # only a floor: its extent
        pts = floor_pts
    if not pts and info.bounds is not None:
        pts = [np.array(info.bounds.lo[:2]), np.array(info.bounds.hi[:2])]
    pts = np.clip(np.array(pts), -INFINITE, INFINITE) if pts else np.array([[-5.0, -5.0], [5.0, 5.0]])
    x0, y0 = pts.min(axis=0) - 0.5
    x1, y1 = pts.max(axis=0) + 0.5
    if res is None:
        res = max(0.01, round(max(x1 - x0, y1 - y0) / MAX_PX + 0.0005, 3))
    return Grid(x0, y0, x1, y1, res)


def compute(info, kinds=None, res=None):
    """Maps + candidates of an analyzed scene (used by tools/create_usd_task.py for the automatic pose)."""
    grid = scene_grid(info, res)
    maps = Maps(info, grid)
    return maps, find_candidates(maps, kinds or list(KIND), content=content_mask(grid, info.visuals))


def content_mask(grid, visuals):
    """Where the scene's visible geometry is (uint8 0/1), without huge prims (ground, terrain, sky)."""
    content = np.zeros((grid.h, grid.w), np.uint8)
    for _, t in visuals:
        ext = t[:, :, :2].max(axis=1) - t[:, :, :2].min(axis=1)
        t = t[(ext < 40).all(axis=1)]
        if len(t):
            _fill(content, grid.fixed(t[:, :, :2]), 1)
    return content


# ------------------------------------------------------------------------------------------------ rendering
def visual_triangles(info, cut_z):
    """Visible triangles below ``cut_z`` (task coordinates) and their colors, for the pictures."""
    tris, cols = [], []
    for prim, t in info.visuals:
        t = t[t[:, :, 2].min(axis=1) <= cut_z]
        if not len(t):
            continue
        tris.append(t)
        cols.append(np.repeat(mesh_color(prim)[None], len(t), axis=0))
    if not tris:
        return np.zeros((0, 3, 3)), np.zeros((0, 3))
    return np.concatenate(tris), np.concatenate(cols)


def render(grid: Grid, tris, cols, maps: Maps | None = None):
    img = np.full((grid.h, grid.w, 3), 40, np.uint8)
    if len(tris):
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        nz = np.abs(n[:, 2]) / np.maximum(np.linalg.norm(n, axis=1), 1e-12)
        zm = tris[:, :, 2].mean(axis=1)
        shade = (0.55 + 0.45 * nz) * (0.82 + 0.18 * np.clip(zm / 1.5, 0, 1))
        bgr = np.clip(cols[:, ::-1] * shade[:, None] * 255, 0, 255).astype(np.int32)
        px = grid.fixed(tris[:, :, :2])
        small, q = _split_small(px)
        zbuf = np.full((grid.h, grid.w), -np.inf, np.float32) if small.any() else None
        for i in np.where(~small)[0][np.argsort(zm[~small], kind="stable")]:  # lowest first: higher faces cover
            cv2.fillConvexPoly(img, px[i], tuple(int(c) for c in bgr[i]), cv2.LINE_8, 2)
            if zbuf is not None:
                cv2.fillConvexPoly(zbuf, px[i], float(zm[i]), cv2.LINE_8, 2)
        if small.any():  # tiny triangles: their corner pixels, the highest per pixel, where above the big ones
            o = np.argsort(zm[small], kind="stable")
            v, ok = _vertex_px(q[o], img.shape)
            zs_, cs_ = np.repeat(zm[small][o], 3)[ok], np.repeat(bgr[small][o], 3, axis=0)[ok]
            v = v[ok]
            top = np.full((grid.h, grid.w), -np.inf, np.float32)
            tcol = np.zeros_like(img)
            top[v[:, 1], v[:, 0]] = zs_  # ascending order: the highest is written last
            tcol[v[:, 1], v[:, 0]] = cs_
            over = top >= zbuf
            img[over] = tcol[over]
        # vertical faces (walls, cabinet sides, ...) project to lines: draw them on top, brightened, 2 px wide
        zs = tris[:, :, 2].max(axis=1) - tris[:, :, 2].min(axis=1)
        vert = np.where((nz < 0.3) & (zs > 0.15))[0]
        light = np.clip(cols[:, ::-1] * 255 * 0.6 + 90, 0, 255).astype(np.int32)
        for i in vert[np.argsort(tris[vert, :, 2].max(axis=1), kind="stable")]:
            cv2.polylines(img, [px[i]], True, tuple(int(c) for c in light[i]), 2, cv2.LINE_AA, 2)
    return img


THUMB_SIZE = (800, 600)  # px (4:3, the launcher's task cards)
THUMB_VIEW = (-1.3, -0.6, 1.3, 1.35)  # [m] robot frame window (4:3): right -1.3 .. 1.3, back 0.6 .. 1.35 in front


def thumbnail(tris, cols, pose, kind, out_path, size=THUMB_SIZE):
    """Task preview image without the simulator: top view around the robot, the robot facing up (its standing
    place, heading and footprint). ``tris`` / ``cols``: visual_triangles(); pose (x, y, yaw [rad])."""
    x, y, yaw = pose
    f, l = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
    x0, y0, x1, y1 = THUMB_VIEW
    grid = Grid(x0, y0, x1, y1, (x1 - x0) / size[0])
    if len(tris):
        rel = tris[:, :, :2] - np.array([x, y])
        view = np.concatenate([np.stack([-(rel @ l), rel @ f], axis=-1), tris[:, :, 2:]], axis=-1)  # right, forward, z
        lo, hi = view[:, :, :2].min(axis=1), view[:, :, :2].max(axis=1)
        sel = (hi[:, 0] >= x0) & (lo[:, 0] <= x1) & (hi[:, 1] >= y0) & (lo[:, 1] <= y1)
        img = render(grid, view[sel], cols[sel])
    else:
        img = render(grid, tris, cols)
    img = img[:size[1], :size[0]]
    k = KIND[kind]
    over = img.copy()

    def poly(rect):
        (a0, a1), (b0, b1) = rect  # robot frame: a forward, b left -> view (-b, a)
        return np.round(grid.px(np.array([[-b, a] for a, b in ((a0, b0), (a1, b0), (a1, b1), (a0, b1))])) * 4).astype(np.int32)

    cv2.fillPoly(over, [poly(k["base"])], (245, 245, 245), cv2.LINE_AA, 2)
    cv2.fillPoly(over, [poly(k["body"])], (210, 210, 210), cv2.LINE_AA, 2)
    img = cv2.addWeighted(over, 0.75, img, 0.25, 0)
    accent = (255, 140, 30)  # BGR blue-ish
    cv2.polylines(img, [poly(k["base"])], True, accent, 2, cv2.LINE_AA, 2)
    c = np.round(grid.px(np.array([0.0, 0.0]))).astype(int)
    tip = np.round(grid.px(np.array([0.0, k["edge"] + 0.25]))).astype(int)
    cv2.arrowedLine(img, tuple(int(v) for v in c), tuple(int(v) for v in tip), accent, 4, cv2.LINE_AA, tipLength=0.25)
    cv2.circle(img, tuple(int(v) for v in c), 7, accent, -1, cv2.LINE_AA)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    cv2.imwrite(out_path, img, [cv2.IMWRITE_JPEG_QUALITY, 88])


def warnings(info, maps: Maps, grid: Grid) -> list:
    """Things about the scene the user should know when picking a pose (Chinese, shown by the launcher)."""
    out = []
    if info.missing:
        out.append(f"场景中有 {len(info.missing)} 个引用的资产无法打开（家具 / 物体缺失，也就没有它们的台面站位），"
                   f"例如 {info.missing[0]}。把缺失的资产一起拷贝过来后点“重新分析”。")
    if maps.no_colliders:
        out.append("场景没有碰撞体：站位按可见几何估计，但仿真中机器人会穿过墙和家具、物体会掉下去。建议先给场景加碰撞体。")
    elif maps.visual_only:
        out.append(f"{len(maps.visual_only)} 个可见物体没有碰撞体（仿真中可以穿过），已按障碍物处理，例如 "
                   f"{info.rel(maps.visual_only[0])}。")
    if info.floor_z:
        out.append(f"地面在 USD 中的高度是 {info.floor_z:.2f} m：生成的任务把场景下移 {info.floor_z:.2f} m（地面在 z 0），"
                   "这里的坐标都是下移之后的。")
    if info.floor_source is None and not info.has_floor:
        out.append("没有找到地面：任务会在 z 0 加一个地面。")
    elif not info.has_floor:
        out.append("地面没有碰撞体：任务会在 z 0 加一个地面。")
    if not info.default_prim:
        out.append(f"USD 没有 defaultPrim：任务引用它的全部 {len(info.root_prims)} 个根节点。")
    if grid.res > 0.03:
        out.append(f"场景很大，俯视图精度 {grid.res * 100:.0f} cm/像素：选好后请放大确认站位。")
    return out


def run(usd, out, cut_z=1.7, res=None, kinds=None):
    t0 = time.time()
    info = analyze(usd)
    print(f"[topview] {len(info.colliders)} colliders, {len(info.visuals)} visible prims, floor at "
          f"{info.floor_z:.2f} m ({info.floor_source or 'none'})", flush=True)
    tris, cols = visual_triangles(info, cut_z)
    grid = scene_grid(info, res)
    maps = Maps(info, grid)
    kinds = kinds or list(KIND)
    cands = find_candidates(maps, kinds, content=content_mask(grid, info.visuals))
    os.makedirs(out, exist_ok=True)
    cv2.imwrite(os.path.join(out, "top.png"), render(grid, tris, cols, maps))
    cv2.imwrite(os.path.join(out, "masks.png"), np.dstack([maps.floor, maps.high, maps.low]))  # BGR -> R low, G high, B floor
    cv2.imwrite(os.path.join(out, "surf.png"), np.clip(np.round(maps.surf * 100), 0, 255).astype(np.uint8))
    # height slab occupancy for the picker: occ0.png bits 0..23, occ1.png bits 24..35 (R: low byte, G, B: high byte)
    for name, shift in (("occ0.png", 0), ("occ1.png", 24)):
        v = (maps.occ >> shift) & 0xFFFFFF
        cv2.imwrite(os.path.join(out, name), np.dstack([(v >> 16) & 255, (v >> 8) & 255, v & 255]).astype(np.uint8))
    marker = None
    if "RobotBase" in info.markers:
        box, yaw = info.markers["RobotBase"]
        c = box.center
        marker = {"x": round(float(c[0]), 3), "y": round(float(c[1]), 3), "yaw": round(math.degrees(yaw), 1)}
    st = os.stat(usd)
    meta = {
        "version": VERSION, "usd": os.path.abspath(usd), "mtime": st.st_mtime, "size": st.st_size, **grid.meta(),
        "cut_z": cut_z, "has_floor": info.has_floor, "ref_surface_z": REF_SURFACE_Z, "low_z": LOW_Z, "margin": MARGIN,
        "reach": REACH,
        "arm": {"slab": SLAB, "n_slabs": N_SLABS, "x0": ARM_X0, "edge_gap": ARM_EDGE_GAP, "half_width": ARM_HALF_WIDTH,
                "below": ARM_BELOW, "above": ARM_ABOVE, "over_depth": OVER_DEPTH, "over_half_width": OVER_HALF_WIDTH,
                "over_above": OVER_ABOVE, "over_free_min": OVER_FREE_MIN, "same_level": SAME_LEVEL, "surf_eps": SURF_EPS},
        "kinds": {k: {"edge": v["edge"], "base": v["base"], "body": v["body"], "joints": v["joints"],
                      "lift": [list(l) for l in v.get("lift") or []]} for k, v in KIND.items() if k in kinds},
        "profiles": {k: {"kind": v["kind"], "suffix": v["suffix"]} for k, v in PROFILES.items()},
        "marker": marker, "candidates": cands, "zone": getattr(maps, "zone_kind", None),
        "missing_assets": {"count": len(info.missing), "examples": info.missing[:5]},
        "floor_z": round(info.floor_z, 3), "visual_only": {"count": len(maps.visual_only), "examples": maps.visual_only[:5]},
        "no_colliders": maps.no_colliders, "warnings": warnings(info, maps, grid),
        "stats": {"triangles": int(len(tris)), "colliders": len(info.colliders), "seconds": round(time.time() - t0, 1)},
    }
    with open(os.path.join(out, "meta.json"), "w") as f:
        json.dump(meta, f, ensure_ascii=False)
    return meta


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--usd", required=True)
    ap.add_argument("--out", required=True, help="output directory")
    ap.add_argument("--cut-z", type=float, default=1.7, help="geometry above this height [m] is not drawn (ceilings)")
    ap.add_argument("--res", type=float, default=None, help="metres per pixel (default: fit %d px)" % MAX_PX)
    a = ap.parse_args()
    usd = os.path.abspath(os.path.expanduser(a.usd))
    print(f"[topview] analyzing {usd}", flush=True)
    meta = run(usd, a.out, a.cut_z, a.res)
    for w in meta["warnings"]:
        print(f"[topview] ! {w}", flush=True)
    ok = [c for c in meta["candidates"] if any(p["ok"] for p in c["poses"].values())]
    print(f"[topview] {meta['width']}x{meta['height']} px, {meta['res']} m/px, {meta['stats']['triangles']} triangles, "
          f"{len(ok)} candidate poses, {meta['stats']['seconds']} s", flush=True)
    for c in meta["candidates"][:10]:
        best = ", ".join(f"{k} {p['score']}" + ("" if p["ok"] else "(-)") for k, p in c["poses"].items())
        z = f"surface {c['surface_z']:.2f} m" if c["surface_z"] is not None else "open floor"
        print(f"  #{c['id']:2d} {c['type']:7s} at ({c['anchor'][0]:.2f}, {c['anchor'][1]:.2f}) {z}: {best}", flush=True)
    print("RESULT_JSON " + json.dumps({"out": a.out, "candidates": len(meta["candidates"])}), flush=True)


if __name__ == "__main__":
    main()
