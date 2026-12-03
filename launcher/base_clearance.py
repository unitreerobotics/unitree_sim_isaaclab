#!/usr/bin/env python3
# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Clearance of a mobile base from obstacle points measured by the robot's own cameras (pure geometry, nothing moves).

Frame: the base frame of the odometry, x forward, y left, metres. The body envelope `footprint` gives the half extents
of the outline from the odometry origin: front / back / left / right, including the arms as they are held (the
repo keeps no robot dimensions: the caller knows or measures them). An obstacle is a point, optionally with a radius
(the surface point of a measured object is not its centre). `margin` is kept between the outline and the obstacle:
it covers odometry error (1 - 2 cm) and the overshoot of a motion.

Turning is checked on the circle swept by the outline's farthest corner about the origin.
"""

from __future__ import annotations

import math

FOOTPRINT_KEYS = ("front", "back", "left", "right")


def parse_footprint(fp) -> dict:
    if not isinstance(fp, dict) or any(k not in fp for k in FOOTPRINT_KEYS):
        raise ValueError("footprint: {front, back, left, right} [m], half extents of the body envelope from the "
                         "odometry origin, arms included")
    out = {}
    for k in FOOTPRINT_KEYS:
        try:
            v = float(fp[k])
        except (TypeError, ValueError):
            raise ValueError(f"footprint.{k} must be a number [m]") from None
        if not math.isfinite(v) or v < 0:
            raise ValueError(f"footprint.{k} must be a finite length >= 0")
        out[k] = v
    return out


def parse_obstacles(obstacles) -> list:
    """[(x, y, radius)] from {x, y, radius?} or {point: [x, y, z]} (locate_point's output), base frame [m]."""
    if not isinstance(obstacles, list):
        raise ValueError("obstacles: a list of points in the base frame [m]: {x, y, radius?} or {point: [x, y, z]} "
                         "(from locate_point). An empty list means nothing was seen around the base.")
    out = []
    for i, p in enumerate(obstacles):
        try:
            if isinstance(p, dict) and "point" in p:
                x, y = float(p["point"][0]), float(p["point"][1])
            else:
                x, y = float(p["x"]), float(p["y"])
            rr = float(p.get("radius", 0.0) or 0.0) if isinstance(p, dict) else 0.0
        except (TypeError, KeyError, ValueError, IndexError):
            raise ValueError(f"obstacles[{i}]: needs x and y [m] (base frame), radius [m] optional") from None
        if not all(math.isfinite(v) for v in (x, y, rr)) or rr < 0:
            raise ValueError(f"obstacles[{i}]: x, y finite and radius >= 0")
        out.append((x, y, rr))
    return out


def to_frame(pts, pose0, pose1) -> list:
    """Points given in the base frame at pose0 (x, y, yaw of the odometry), expressed in the base frame at pose1."""
    c0, s0 = math.cos(pose0[2]), math.sin(pose0[2])
    c1, s1 = math.cos(pose1[2]), math.sin(pose1[2])
    out = []
    for x, y, rr in pts:
        wx, wy = c0 * x - s0 * y + pose0[0], s0 * x + c0 * y + pose0[1]
        dx, dy = wx - pose1[0], wy - pose1[1]
        out.append((c1 * dx + s1 * dy, -s1 * dx + c1 * dy, rr))
    return out


def _ahead(pts, fwd_len, back_len, left, right, m) -> float:
    """Metres the body can go straight ahead (+x) before an obstacle reaches the outline plus margin. inf: none."""
    best = math.inf
    for x, y, rr in pts:
        e = m + rr
        if not (-right - e <= y <= left + e):  # beside the path of the body
            continue
        if x > fwd_len + e:
            best = min(best, x - fwd_len - e)
        elif 0.0 < x <= fwd_len + e:  # already inside the zone in front of the body
            return 0.0
        # x <= 0 inside the rear zone: moving ahead takes the body away from it
    return best


def check(pts, fp: dict, margin: float) -> dict:
    """Clearance numbers for the obstacles `pts` (base frame) around the body `fp`.

    nearest_gap: smallest distance from the outline to an obstacle surface (negative: inside it), no margin.
    forward_free / backward_free: metres the body may travel before an obstacle reaches outline + margin.
    turn_gap: distance from the swept circle to the nearest obstacle surface; a turn needs turn_gap >= margin.
    """
    f, b, l, r = fp["front"], fp["back"], fp["left"], fp["right"]
    nearest, turn_gap = math.inf, math.inf
    reach = math.hypot(max(f, b), max(l, r))
    for x, y, rr in pts:
        dx = max(-b - x, 0.0, x - f)
        dy = max(-r - y, 0.0, y - l)
        if dx == 0.0 and dy == 0.0:  # inside the outline: depth to the nearest edge, negative
            gap = -min(x + b, f - x, y + r, l - y) - rr
        else:
            gap = math.hypot(dx, dy) - rr
        nearest = min(nearest, gap)
        turn_gap = min(turn_gap, math.hypot(x, y) - rr - reach)
    return {"nearest_gap": nearest,
            "forward_free": _ahead(pts, f, b, l, r, margin),
            "backward_free": _ahead([(-x, y, rr) for x, y, rr in pts], b, f, l, r, margin),
            "turn_gap": turn_gap, "margin": margin, "points": len(pts)}


def json_number(v):
    """inf (nothing in the way) -> None for JSON; other numbers rounded to mm."""
    return None if v is None or not math.isfinite(v) else round(float(v), 3)
