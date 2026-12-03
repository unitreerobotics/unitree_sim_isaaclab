#!/usr/bin/env python3
# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Assemble an arbitrary USD scene and the Unitree robots into simulation tasks (one task per robot).

    python tools/create_usd_task.py --usd ~/scenes/kitchen/scene.usda [--name Kitchen] \\
        [--robots r1a7d-dex1,g1d-dex1,h2d-dex1] [--robot-pose 6.3,-2.0,0] [--check]

then run e.g.

    python sim_main.py --device cuda --task Isaac-Kitchen-R1A7D-Dex1-Joint --enable_dex1_dds --robot_type r1a7d

What it does:
  1. analyzes the USD (units / up axis, floor, lights, physics scene, rigid bodies, articulations, colliders,
     a ``RobotBase`` marker) and prints what it found;
  2. copies the USD and every file it depends on to assets/scenes/<name>/src/ and writes a wrapper layer
     (assets/scenes/<name>/scene_isaaclab.usda) that deactivates the scene's own physics scene (Isaac Lab owns it);
  3. robot standing pose: --robot-poses / --robot-pose, else a prim named ``RobotBase`` in the USD (position +
     heading), else the best place at a work surface (tools/usd_task/topview.py: facing a table / counter edge at
     the reference distance, collision-free, lift column set to the surface height), else the most open floor spot
     inside the scene (its rooms, not the ground around it), else a free spot near the middle of the scene.
     Coordinates are task coordinates: metres, Z up, the floor at z 0 - a scene whose floor is not at 0 (a building
     level) is moved down by its floor height (SPEC scene_pos);
  4. writes tasks/common_scene/usd_scene_<name>.py (scene spec; the robot pose is edited THERE) and, per robot, a
     task package tasks/usd_tasks/<name>_<robot>/ derived from the robot's reference
     task (robot, cameras, observations, actions and DDS unchanged);
  5. scene check (default; --no-scene-check skips it): runs the first task headless on GPU for 1000 steps and
     checks the scene physics, once per scene - the robots share it: what settling at start-up did (props that
     fell off their support, standing props knocked over), props at rest and upright during the run, no NaN, doors
     / drawers untouched, the props back in place after a reset; props that creep are counted.
     Scene repair (default; --no-scene-repair skips it): if props fall / tip over / slide, the check is repeated
     with other physics settings (SCENE_REPAIRS) and the best one is written into the scene spec
     (SPEC["physics_fixes"]). What is left is listed (manual fixes: SPEC box_colliders / prop_offsets).
     Collider trials (part of the repair): every product the check finds not at rest - rocking in place, moved,
     tipped, fell - is run with the other collider (convex hull <-> SDF); per product the one that measures better
     is kept, the combination is run once more and only written into the spec (physics_fixes "prop_colliders") if
     that run is no worse. Nothing is changed without a run that shows it;
     --recheck TASK_ID runs this step alone for an existing task (nothing is generated);
  6. --check: runs every task headless (robot stable, no NaN, scene doors / drawers untouched by the robot) and
     renders a preview to img/tasks/<task>.jpg (--check-device, default cuda).

The scene is simulated as it is (its rigid bodies, doors, lights); the tasks have no task object or success
condition. Re-running the tool keeps generated files you edited (e.g. the robot pose); --force overwrites them.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import time
import os
import re
import shutil
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)

from tools.usd_task.analyze import Box, analyze, report  # noqa: E402

PROFILES = {
    "g129-dex1": dict(suffix="G129-Dex1", robot_type="g129", hand="--enable_dex1_dds", kind="g1",
                      ref="tasks.g1_tasks.pick_place_cylinder_g1_29dof_dex1.pickplace_cylinder_g1_29dof_dex1_joint_env_cfg:PickPlaceG129DEX1BaseFixEnvCfg"),
    "g129-dex3": dict(suffix="G129-Dex3", robot_type="g129", hand="--enable_dex3_dds", kind="g1",
                      ref="tasks.g1_tasks.pick_place_cylinder_g1_29dof_dex3.pickplace_cylinder_g1_29dof_dex3_joint_env_cfg:PickPlaceG129DEX3JointEnvCfg"),
    "g129-inspire": dict(suffix="G129-Inspire", robot_type="g129", hand="--enable_inspire_dds", kind="g1",
                         ref="tasks.g1_tasks.pick_place_cylinder_g1_29dof_inspire.pickplace_cylinder_g1_29dof_inspire_env_cfg:PickPlaceG129InspireBaseFixEnvCfg"),
    "g1d-dex1": dict(suffix="G1D-Dex1", robot_type="g1d", hand="--enable_dex1_dds", kind="g1d",
                     ref="tasks.g1d_tasks.pick_place_cylinder_g1d_dex1.pickplace_cylinder_g1d_dex1_joint_env_cfg:PickPlaceG1DDEX1JointEnvCfg"),
    "g1d-dex3": dict(suffix="G1D-Dex3", robot_type="g1d", hand="--enable_dex3_dds", kind="g1d",
                     ref="tasks.g1d_tasks.pick_place_cylinder_g1d_dex3.pickplace_cylinder_g1d_dex3_joint_env_cfg:PickPlaceG1DDEX3JointEnvCfg"),
    "r1a7d-dex1": dict(suffix="R1A7D-Dex1", robot_type="r1a7d", hand="--enable_dex1_dds", kind="r1a7d",
                     ref="tasks.r1a7d_tasks.pick_place_cylinder_r1a7d_dex1.pickplace_cylinder_r1a7d_dex1_joint_env_cfg:PickPlaceR1A7DDEX1JointEnvCfg"),
    "h2d-dex1": dict(suffix="H2D-Dex1", robot_type="h2d", hand="--enable_dex1_dds", kind="h2d",
                     ref="tasks.h2d_tasks.pick_place_cylinder_h2d_dex1.pickplace_cylinder_h2d_dex1_joint_env_cfg:PickPlaceH2DDEX1JointEnvCfg"),
    # Dex2-5: the hands are torque motors 31..34 of rt/lowcmd, no hand DDS flag
    "r1a7d-dex2_5": dict(suffix="R1A7D-Dex2_5", robot_type="r1a7d", hand="", kind="r1a7d",
                       ref="tasks.r1a7d_tasks.pick_place_cylinder_r1a7d_dex2_5.pickplace_cylinder_r1a7d_dex2_5_joint_env_cfg:PickPlaceR1A7DDEX25JointEnvCfg"),
}
KIND = {
    # root height that puts the robot on the floor; footprint (robot frame, x forward) for the free-spot search;
    # editable joints written to the spec (lift column).
    # Placement at a work surface (tools/usd_task/topview.py), taken from the reference tasks (table top 0.79 m):
    #   edge    distance robot root -> the surface edge it faces
    #   body    footprint (robot frame) of the upper body, checked from LOW_Z to 1.8 m; the base footprint is checked
    #           below LOW_Z (it may reach under a table top)
    #   lift    [(joint, lo, hi)]: joints that raise the work height 1:1 (default = ``joints``); used to match the
    #           surface height (lift = surface height - 0.79 m, spread over the joints)
    #   hands   (x0, x1, y, z0, z1): where the forearms / wrists / hands are when the robot appears (default joints,
    #           arms at 0; the part ahead of the body, robot frame, z relative to the work height, at the lift of
    #           that work height). Must be free of everything - also the objects on the surface - or the robot
    #           knocks them over in its first physics step (2026-11-25: a supermarket shelf). Computed with the
    #           two-arm reach policy's sphere model (arm_reach, the URDF of the robot type).
    "g1": dict(root_z=0.76, base=((-0.25, 0.25), (-0.25, 0.25)), joints={}, lift=[],
               edge=0.17, body=((-0.15, 0.10), (-0.25, 0.25)),
               note="fixed base (pelvis held at this height); z 0.76 puts the feet on the floor"),
    "g1d": dict(root_z=0.1114, base=((-0.35, 0.35), (-0.30, 0.30)), joints={"LZ_mt_Joint": 0.0, "LZ_it_Joint": 0.0},
                lift=[("LZ_mt_Joint", 0.0, 0.21), ("LZ_it_Joint", 0.0, 0.21)],
                edge=0.35, body=((-0.25, 0.15), (-0.30, 0.30)), hands=(0.121, 0.449, 0.222, 0.067, 0.189),
                note="z 0.1114 puts the wheels on the floor; lift: LZ_mt_Joint / LZ_it_Joint 0 .. 0.21 m each"),
    "h2d": dict(root_z=0.0861, base=((-0.35, 0.32), (-0.30, 0.30)), joints={"waist_heave_joint": -0.30},
                lift=[("waist_heave_joint", -0.45, 0.0)],
                edge=0.37, body=((-0.25, 0.15), (-0.30, 0.30)), hands=(0.114, 0.505, 0.236, -0.464, -0.360),
                note="z 0.0861 puts the chassis on the floor; lift: waist_heave_joint -0.45 (lowest) .. 0 m (height = joint + 0.45)"),
    "r1a7d": dict(root_z=0.155, base=((-0.35, 0.35), (-0.30, 0.30)), joints={"lift_stage1_joint": 0.27, "lift_stage2_joint": 0.27},
                  lift=[("lift_stage1_joint", 0.0, 0.425), ("lift_stage2_joint", 0.0, 0.425)],
                  edge=0.33, body=((-0.25, 0.15), (-0.30, 0.30)), hands=(0.108, 0.502, 0.211, -0.009, 0.129),
                  note="z 0.155 puts the wheels on the floor; lift: lift_stage1/2_joint 0 .. 0.425 m each"),
}
MARGIN = 0.10  # [m] free space around the robot footprint for the automatic spot


# ---------------------------------------------------------------------- helpers
def snake(name: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")


def camel(name: str) -> str:
    return "".join(w[:1].upper() + w[1:] for w in re.split(r"[^A-Za-z0-9]+", name) if w)


def floats(s, n):
    v = [float(x) for x in s.split(",")]
    if len(v) != n:
        raise argparse.ArgumentTypeError(f"expected {n} comma-separated numbers: {s}")
    return v


def stage(key: str, label: str, pct: int):
    """Progress line for the launcher (launcher/task_builder.py shows it as a progress bar)."""
    print("STAGE_JSON " + json.dumps({"key": key, "label": label, "pct": pct}, ensure_ascii=False), flush=True)


def footprint(x, y, yaw, base, margin=MARGIN, z0=0.03, z1=1.8):
    (bx0, bx1), (by0, by1) = base
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(x + c * px - s * py, y + s * px + c * py) for px in (bx0 - margin, bx1 + margin) for py in (by0 - margin, by1 + margin)]
    return Box((min(p[0] for p in pts), min(p[1] for p in pts), z0), (max(p[0] for p in pts), max(p[1] for p in pts), z1))


def on_floor(info, x, y):
    """A floor collider (top near z 0) exists at (x, y) - or the scene has none (a ground plane is added)."""
    if not info.has_floor:
        return True
    for c in info.colliders:
        if c.box.lo[2] > 0.1 or not c.box.contains_xy(x, y):
            continue
        z = c.top_at(x, y, 0.06)
        if z is not None and -0.1 <= z <= 0.06:
            return True
    return False


SEARCH_RADIUS = 20.0  # [m] free-spot search around the middle of the scene (large scenes: give --robot-pose)


def robot_poses_arg(text, robots) -> dict:
    """--robot-poses JSON -> {robot key: {x, y, yaw [deg], joint_pos}} (only keys of ``robots``)."""
    if not text:
        return {}
    try:
        raw = json.loads(text)
        out = {}
        for key, v in raw.items():
            if key not in robots:
                continue
            jp = {str(j): float(q) for j, q in (v.get("joint_pos") or {}).items()}
            out[key] = {"x": float(v["x"]), "y": float(v["y"]), "yaw": float(v.get("yaw", 0.0)), "joint_pos": jp}
        return out
    except (ValueError, TypeError, KeyError, AttributeError) as e:
        raise SystemExit(f"[create_usd_task] bad --robot-poses ({e}): {text}")


def free_spot(info, base):
    """Free floor spot closest to the middle of the scene (yaw 0), searched on a 0.25 m grid within SEARCH_RADIUS."""
    b = info.bounds
    cx, cy = (b.lo[0] + b.hi[0]) / 2, (b.lo[1] + b.hi[1]) / 2
    step = 0.25
    nx = min(int((b.hi[0] - b.lo[0]) / step / 2) + 1, int(SEARCH_RADIUS / step))
    ny = min(int((b.hi[1] - b.lo[1]) / step / 2) + 1, int(SEARCH_RADIUS / step))
    cands = sorted(((cx + i * step, cy + j * step) for i in range(-nx, nx + 1) for j in range(-ny, ny + 1)),
                   key=lambda p: (p[0] - cx) ** 2 + (p[1] - cy) ** 2)
    for x, y in cands:
        if on_floor(info, x, y) and not info.obstacles(footprint(x, y, 0.0, base)):
            return x, y
    return None


# ---------------------------------------------------------------------- USD packaging
# relative module paths: ".::a", "..::lib::b" and weak relative "OmniPBR_ClearCoat" (looked up next to the importing
# module first); "::df" etc. are the standard library / search path modules
_MDL_IMPORT = re.compile(r"\b(?:import|using)\s+((?:\.\.?::)*\w+(?:::\w+)*)")
_MDL_FILE = re.compile(r"""["']([^"'\n]+\.(?:png|jpe?g|exr|hdr|tga|bmp|tiff?|dds|ktx|mdl))["']""", re.I)


def mdl_dependencies(mdl_files) -> set:
    """Files that MDL modules use through relative paths, recursively: modules they import ("import .::OmniPBR_ClearCoat",
    "using ..::lib::base import ...") and textures / modules named by relative file paths in strings."""
    out, todo = set(), [os.path.abspath(f) for f in mdl_files]
    seen = set(todo)
    while todo:
        f = todo.pop()
        try:
            text = open(f, encoding="utf-8", errors="replace").read()
        except OSError:
            continue
        here = os.path.dirname(f)
        found = []
        for mod in _MDL_IMPORT.findall(text):
            parts = mod.split("::")
            d = here
            while parts and parts[0] in (".", ".."):
                if parts.pop(0) == "..":
                    d = os.path.dirname(d)
            for k in range(len(parts), 0, -1):  # the module file: the longest prefix that exists (the rest are names)
                cand = os.path.join(d, *parts[:k]) + ".mdl"
                if os.path.isfile(cand):
                    found.append(cand)
                    break
        for rel in _MDL_FILE.findall(text):
            if not os.path.isabs(rel) and "://" not in rel:
                cand = os.path.normpath(os.path.join(here, rel))
                if os.path.isfile(cand):
                    found.append(cand)
        for c in found:
            c = os.path.abspath(c)
            if c not in seen:
                seen.add(c)
                out.add(c)
                if c.lower().endswith(".mdl"):
                    todo.append(c)
    return out


def _stage_assets(usd: str) -> set:
    """Files the composed stage of ``usd`` resolves through asset-valued attributes / metadata (all prims incl. the
    instance prototypes, every asset and asset[] attribute, e.g. textures and MDL modules of materials)."""
    from pxr import Sdf, Usd

    stage = Usd.Stage.Open(usd, Usd.Stage.LoadAll)
    out = set()
    prims = list(Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()))
    for proto in stage.GetPrototypes():
        prims += list(Usd.PrimRange(proto))
    for prim in prims:
        for attr in prim.GetAttributes():
            t = attr.GetTypeName()
            if t not in (Sdf.ValueTypeNames.Asset, Sdf.ValueTypeNames.AssetArray):
                continue
            try:
                v = attr.Get()
            except Exception:  # noqa: BLE001
                continue
            for a in (v if t == Sdf.ValueTypeNames.AssetArray else [v]) if v is not None else []:
                rp = getattr(a, "resolvedPath", "")
                if rp and os.path.isfile(rp):
                    out.add(os.path.abspath(rp))
    return out


# files of Isaac Sim / Kit / the Python environment (MDL libraries, default materials): present on every machine
# that runs the simulator, not copied
INSTALL_ROOTS = tuple(os.path.realpath(p) + os.sep for p in {sys.prefix, sys.base_prefix})


def _installed(f: str) -> bool:
    return os.path.realpath(f).startswith(INSTALL_ROOTS)


def copy_target(f: str, src_root: str, dest_dir: str) -> str:
    """Where a source file goes in the scene's folder: src/<path in the USD's folder>, or external/<its absolute
    path> for local files outside that folder (e.g. a shared asset library), so the folder holds everything."""
    f = os.path.abspath(f)
    if f.startswith(src_root + os.sep):
        return os.path.join(dest_dir, "src", os.path.relpath(f, src_root))
    return os.path.join(dest_dir, "external", *[p for p in f.split(os.sep) if p])


def _copy_file(f: str, dst: str) -> bool:
    if os.path.exists(dst) and os.path.getmtime(dst) >= os.path.getmtime(f):
        return False
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy2(f, dst)
    return True


def relink_copy(src_root: str, dest_dir: str, copied: dict) -> int:
    """Point the asset paths of the copied layers at the copies: a path whose source target was copied (``copied``:
    source file -> copy) but does not reach that copy from the copied layer (absolute paths, paths leaving the USD's
    folder) becomes a relative path to the copy. Returns the number of rewritten paths."""
    from pxr import Sdf, UsdUtils

    inverse = {v: k for k, v in copied.items()}
    n = 0
    for dst, src in inverse.items():
        if not dst.lower().endswith((".usd", ".usda", ".usdc")):
            continue
        layer = Sdf.Layer.FindOrOpen(dst)
        if layer is None:
            continue
        here_src, here_dst = os.path.dirname(src), os.path.dirname(dst)
        changed = [0]

        def fix(p, here_src=here_src, here_dst=here_dst):
            if not p or "://" in p or ":/" in p[:12] or "<" in p:
                return p
            target = os.path.normpath(p if os.path.isabs(p) else os.path.join(here_src, p))
            new_dst = copied.get(target)
            if new_dst is None:
                return p
            if not os.path.isabs(p) and os.path.normpath(os.path.join(here_dst, p)) == new_dst:
                return p  # already reaches the copy
            rel = os.path.relpath(new_dst, here_dst).replace(os.sep, "/")
            changed[0] += 1
            return rel if rel.startswith(".") else "./" + rel

        UsdUtils.ModifyAssetPaths(layer, fix)
        if changed[0]:
            layer.Save()
            n += changed[0]
    return n


def self_containment(copied_usd: str, dest_dir: str) -> list:
    """Files the copied scene still loads from outside its folder (Isaac Sim's installation excepted)."""
    from pxr import UsdUtils

    layers, assets, _ = UsdUtils.ComputeAllDependencies(copied_usd)
    used = {os.path.abspath(l.realPath) for l in layers if l.realPath} | {os.path.abspath(a) for a in assets}
    used |= _stage_assets(copied_usd)
    root = os.path.realpath(dest_dir) + os.sep
    return sorted(f for f in used if not os.path.realpath(f).startswith(root) and not _installed(f))


def verify_copy(usd_path, copied_usd, dest_dir) -> dict:
    """Every file the source scene resolves (under its folder) must exist in the copy: copy what is missing (and the
    MDL modules those import), report what still fails. {"checked", "repaired", "missing"}."""
    src_root = os.path.dirname(os.path.abspath(usd_path))
    want = {f for f in _stage_assets(usd_path) if not _installed(f)}
    want |= mdl_dependencies([f for f in want if f.lower().endswith(".mdl")])
    repaired, copied = [], {}
    for f in sorted(want):
        dst = copy_target(f, src_root, dest_dir)
        copied[os.path.abspath(f)] = dst
        if not os.path.exists(dst):
            _copy_file(f, dst)
            repaired.append(os.path.relpath(dst, dest_dir))
    return {"checked": len(want), "repaired": repaired, "copied": copied}


def copy_scene(usd_path, dest_dir):
    """Copy the USD and its dependencies (sublayers, references, textures, ...) keeping relative paths; MDL modules
    bring what they import / load by relative paths (mdl_dependencies)."""
    from pxr import UsdUtils

    src_root = os.path.dirname(os.path.abspath(usd_path))
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(usd_path)
    files = {os.path.abspath(l.realPath) for l in layers if l.realPath} | {os.path.abspath(a) for a in assets}
    files |= mdl_dependencies([f for f in files if f.lower().endswith(".mdl")])
    external, copied = [], {}
    for f in sorted(files):
        if _installed(f):
            continue  # Isaac Sim's own files (present wherever the simulator runs)
        if not f.startswith(src_root + os.sep):
            external.append(f)  # outside the USD's folder: copied to external/
        dst = copy_target(f, src_root, dest_dir)
        _copy_file(f, dst)
        copied[f] = dst
    copy_scene.copied = copied
    return os.path.join(dest_dir, "src", os.path.relpath(os.path.abspath(usd_path), src_root)), len(files), external, list(unresolved)


SCENES_DIR = os.path.join(REPO, "assets", "scenes")


def _sha1(path: str) -> str:
    h = hashlib.sha1()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def scene_store(usd: str, name: str) -> tuple:
    """(directory, reused) of the copy of the scene ``usd`` in assets/scenes/: one copy per scene however many task
    names use it. Found by (1) ``usd`` lying inside an imported scene, (2) the source path recorded in its
    source.json, (3) the same root USD file content (scenes imported before source.json existed). Otherwise a new
    directory named after the task (suffixed when that name holds another scene)."""
    real = os.path.realpath(usd)
    scenes = os.path.realpath(SCENES_DIR)
    if real.startswith(scenes + os.sep):  # an imported scene itself
        return os.path.join(SCENES_DIR, os.path.relpath(real, scenes).split(os.sep)[0]), True
    digest = _sha1(real)
    base = os.path.basename(real)
    by_content = None
    for d in sorted(os.listdir(SCENES_DIR)) if os.path.isdir(SCENES_DIR) else []:
        path = os.path.join(SCENES_DIR, d)
        meta = os.path.join(path, "source.json")
        if os.path.isfile(meta):
            try:
                src = json.load(open(meta))
            except (OSError, ValueError):
                src = {}
            if src.get("source") == real or src.get("sha1") == digest:
                return path, True
        elif by_content is None:
            for f in (os.path.join(path, "src", base),):
                if os.path.isfile(f) and _sha1(f) == digest:
                    by_content = path
    if by_content:
        return by_content, True
    dest, k = os.path.join(SCENES_DIR, snake(name)), 2
    while os.path.exists(dest):  # that name holds another scene
        dest, k = os.path.join(SCENES_DIR, f"{snake(name)}_{k}"), k + 1
    return dest, False


def scene_render_settings(usd) -> dict:
    """Render settings saved in the scene's root layer (customLayerData renderSettings, keys like "rtx:reflections:..."),
    plain values only."""
    from pxr import Sdf

    try:
        rs = (Sdf.Layer.FindOrOpen(usd).customLayerData or {}).get("renderSettings") or {}
    except Exception:  # noqa: BLE001
        return {}
    out = {}
    for k, v in dict(rs).items():
        if isinstance(v, (bool, int, float, str)):
            out[str(k)] = v
        elif isinstance(v, (list, tuple)) and all(isinstance(x, (bool, int, float, str)) for x in v):
            out[str(k)] = list(v)
    return out


def prepare_scene(usd, name, net) -> dict:
    """The shared copy of the scene (scene_store / copy_scene / verify_copy) and, when ``net`` lists URLs, their
    download into it (tools/usd_task/remote.py) with the copy's layers pointed at the downloaded files."""
    from tools.usd_task import remote as R

    dest, reused = scene_store(usd, name)
    os.makedirs(dest, exist_ok=True)
    if reused and os.path.realpath(usd).startswith(os.path.realpath(dest) + os.sep):
        print(f"  scene already imported: {os.path.relpath(dest, REPO)} (shared, nothing copied)")
        outside = self_containment(os.path.abspath(usd), dest)
        for f in outside[:10]:
            print(f"  ! the scene copy loads a file from outside {os.path.relpath(dest, REPO)}/: {f}")
        return {"dest": dest, "copied_usd": os.path.abspath(usd), "external": [], "unresolved": [], "outside": outside}
    copied_usd, n, external, unresolved = copy_scene(usd, dest)
    print(f"  {'shared scene' if reused else 'new scene'} {os.path.relpath(dest, REPO)}/src: {n} files checked, "
          f"only new / changed ones copied")
    v = verify_copy(usd, copied_usd, dest)
    print(f"  copy check: {v['checked']} files the scene uses (textures, materials, MDL modules), "
          + ("all present" if not v["repaired"] else f"{len(v['repaired'])} missing ones copied"))
    for f in v["repaired"][:10]:
        print(f"    + {f}")
    if external:
        print(f"  {len(external)} files outside the USD's folder copied into {os.path.relpath(dest, REPO)}/external/")
    src_root = os.path.dirname(os.path.abspath(usd))
    k = relink_copy(src_root, dest, {**getattr(copy_scene, "copied", {}), **v["copied"]})
    if k:
        print(f"  {k} asset paths of the copy pointed at the copied files (relative)")
    if net and net["urls"]:
        d = R.download(net["urls"], dest)
        layers = [os.path.join(r, f) for top in ("src", "remote") for r, _, fs in os.walk(os.path.join(dest, top))
                  for f in fs if f.lower().endswith(R.LAYER_EXT)]
        k = R.rewrite(layers, d["files"])
        left = R.remaining_urls(layers)
        print(f"  network sub-assets: {len(d['files'])} files downloaded / reused ({d['bytes'] / 1e6:.1f} MB, "
              f"cache data/launcher/remote_cache), {k} references pointed at them")
        for u, e in list(d["failed"].items())[:10]:
            print(f"  ! download failed: {u}: {e}")
        for u in left[:10]:
            print(f"  ! still a network reference in the copy: {u}")
        unresolved = [u for u in unresolved if not R.is_url(u)]
        print("REMOTE_DONE_JSON " + json.dumps({"files": len(d["files"]), "mb": round(d["bytes"] / 1e6, 1),
                                                "failed": list(d["failed"])[:20], "left": left[:20]}), flush=True)
    write_source_info(dest, usd, copied_usd)
    outside = self_containment(copied_usd, dest)
    rel = os.path.relpath(dest, REPO)
    if outside:
        print(f"  ! the scene copy still loads {len(outside)} files from outside {rel}/:")
        for f in outside[:10]:
            print(f"    {f}")
    else:
        print(f"  self-contained: every file the scene loads is inside {rel}/ (copy the folder to move the scene)")
    return {"dest": dest, "copied_usd": copied_usd, "external": [], "unresolved": unresolved, "outside": outside}


def write_source_info(dest: str, usd: str, copied_usd: str):
    info = {"source": os.path.realpath(usd), "sha1": _sha1(os.path.realpath(usd)),
            "root": os.path.relpath(copied_usd, dest), "updated": time.strftime("%Y-%m-%d %H:%M:%S")}
    with open(os.path.join(dest, "source.json"), "w") as f:
        json.dump(info, f, ensure_ascii=False, indent=1)


def wrapped_scene(usd):
    """The scene a wrapper written by this tool (assets/scenes/<name>/scene_isaaclab.usda) references, else ``usd``.
    Re-generating tasks from an imported scene must analyze and copy the scene itself: the wrapper is rewritten
    (and copying it would nest the scene one src/ level deeper on every run)."""
    from pxr import Sdf

    if os.path.basename(usd) != "scene_isaaclab.usda":
        return usd
    try:
        layer = Sdf.Layer.OpenAsAnonymous(usd)  # anonymous: does not keep the wrapper's identifier in the registry
    except Exception:  # noqa: BLE001
        return usd
    if layer is None or layer.defaultPrim != "Scene":
        return usd
    paths = set()
    for spec in [layer.GetPrimAtPath("/Scene")] + list(getattr(layer.GetPrimAtPath("/Scene"), "nameChildren", []) or []):
        if spec is None:
            continue
        for ref in spec.referenceList.GetAddedOrExplicitItems():
            if ref.assetPath:
                paths.add(os.path.normpath(os.path.join(os.path.dirname(usd), ref.assetPath)))
    return paths.pop() if len(paths) == 1 and os.path.isfile(next(iter(paths))) else usd


def write_wrapper(path, scene_usd_rel, info):
    """scene_isaaclab.usda: references the copied scene; deactivates its physics scene (Isaac Lab owns one).
    Written to a temporary file and moved in place at the end: the old wrapper stays until the new one is complete
    (and a layer of that name still open in this process does not block it)."""
    from pxr import Usd, UsdGeom

    tmp = path[:-len(".usda")] + f".tmp{os.getpid()}.usda"
    if os.path.exists(tmp):
        os.remove(tmp)
    st = Usd.Stage.CreateNew(tmp)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    scene = UsdGeom.Xform.Define(st, "/Scene").GetPrim()
    if info.default_prim:
        scene.GetReferences().AddReference(scene_usd_rel)
    elif len(info.root_prims) == 1:  # no defaultPrim: reference the only root prim by its path
        scene.GetReferences().AddReference(scene_usd_rel, info.root_prims[0])
    else:  # several root prims: each under /Scene by its name (info.rel() paths are "<root name>/...")
        for r in info.root_prims:
            UsdGeom.Xform.Define(st, "/Scene" + r).GetPrim().GetReferences().AddReference(scene_usd_rel, r)
    st.SetDefaultPrim(scene)
    for p in info.physics_scenes:
        st.OverridePrim("/Scene/" + info.rel(p)).SetActive(False)
    st.GetRootLayer().Save()
    del st
    os.replace(tmp, path)


# ---------------------------------------------------------------------- code generation
HEADER = "# Generated by tools/create_usd_task.py - edit freely; edited files are not overwritten (unless --force).\n"


def write_generated(path, body, force):
    """Write ``body`` with a content hash; keep files edited since they were generated (unless force)."""
    digest = hashlib.sha1(body.encode()).hexdigest()[:12]
    if os.path.exists(path) and not force:
        old = open(path).read()
        m = re.search(r"^# content-hash: (\w+)\n", old, re.M)
        old_body = old.split("\n", 2)[2] if old.startswith(HEADER) else None
        if m is None or old_body is None or hashlib.sha1(old_body.encode()).hexdigest()[:12] != m.group(1):
            print(f"  kept (edited by hand): {os.path.relpath(path, REPO)}")
            return False
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(HEADER + f"# content-hash: {digest}\n" + body)
    print(f"  wrote {os.path.relpath(path, REPO)}")
    return True


def existing_robots(path) -> dict:
    """SPEC["robots"] of an existing scene spec file ({} if none / unreadable)."""
    import ast

    if not os.path.isfile(path):
        return {}
    try:
        tree = ast.parse(open(path).read())
        for node in tree.body:
            if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == "SPEC" for t in node.targets):
                for k, v in zip(node.value.keys, node.value.values):
                    if isinstance(k, ast.Constant) and k.value == "robots":
                        return dict(ast.literal_eval(v))
    except (SyntaxError, ValueError):
        pass
    return {}


def _robot_line(key, entry) -> list:
    """Lines of a kept SPEC["robots"] entry (its values unchanged)."""
    out = []
    if key in PROFILES:
        out.append(f"        # {KIND[PROFILES[key]['kind']]['note']}")
    out.append(f"        {key!r}: {entry!r},")
    return out


def spec_source(args, spec, robots, poses, joints=None, kept=None):
    lines = [
        f'"""Scene spec of the tasks Isaac-{args.name}-* (USD: {os.path.basename(args.usd)}), see tasks/common_scene/usd_scene.py."""',
        "",
        "SPEC = {",
        f'    "name": {args.name!r},',
        f'    "scene_usd": {spec["scene_usd"]!r},',
        f'    "scene_scale": {spec["scene_scale"]!r},  # USD units -> metres',
        f'    "scene_rot": {spec["scene_rot"]!r},  # Y-up -> Z-up',
        f'    "scene_pos": {spec["scene_pos"]!r},  # puts the scene\'s floor (USD height {spec["floor_z"]:.3f} m) on z 0',
        f'    "ground": {spec["ground"]!r},  # add a ground plane (the scene has no floor collider)',
        "    # LIGHTING (restart sim_main.py after editing)",
        f'    "dome_light": {spec["dome_light"]!r},  # dome light intensity, 0: none (only the scene\'s own lights)',
        f'    "dome_color": {spec["dome_color"]!r},  # dome light color [r, g, b] 0..1',
        f'    "scene_lights": {spec["scene_lights"]!r},  # intensity factor of the scene\'s own lights ({spec["n_lights"]} in the USD), 0: off',
        f'    "ambient_light": {spec["ambient_light"]!r},  # renderer ambient light (unshadowed, lights closed rooms too); None: default 1.0, 0: off',
        f'    "robot_metallic": {spec["robot_metallic"]!r},  # keep the metallic robot finish (renders black without an open dome light)',
        "    # ======================================================================================",
        "    # ROBOT STANDING POSE - edit here (metres / degrees, scene coordinates: z up, yaw 0 = facing +x).",
        "    # pos: robot root [x, y, z]; keep z (it puts the robot on the floor). yaw_deg: heading.",
        "    # joint_pos: initial joint positions, e.g. the lift column of G1-D / R1-A7-D (table height).",
        "    # Restart sim_main.py after editing. In Isaac Sim, read a spot's coordinates by selecting a prim",
        "    # and looking at its Transform (Property panel), or place a prim named RobotBase in the USD and",
        "    # re-run tools/create_usd_task.py --force.",
        "    # ======================================================================================",
        '    "robots": {',
    ]
    for key in robots:
        kind = KIND[PROFILES[key]["kind"]]
        x, y, yaw = poses[key]
        lines.append(f"        # {kind['note']}")
        lines.append(f'        {key!r}: {{"pos": [{x:.3f}, {y:.3f}, {kind["root_z"]}], "yaw_deg": {math.degrees(yaw):.1f}, '
                     f'"joint_pos": {(joints or {}).get(key) or kind["joints"]!r}}},')
    for key, entry in (kept or {}).items():  # robots of earlier runs (their tasks use them): unchanged
        lines += _robot_line(key, entry)
    lines += ["    },", "}", ""]
    return "\n".join(lines)


# Generated task packages live in tasks/usd_tasks/, whose __init__.py imports every sub-package: generating a task
# only adds files, no existing file is changed.
USD_TASKS_DIR = os.path.join(REPO, "tasks", "usd_tasks")


def generate(args, spec, robots, poses, joints=None):
    name_s = snake(args.name)
    spec_mod = f"usd_scene_{name_s}"
    spec_path = os.path.join(REPO, "tasks", "common_scene", f"{spec_mod}.py")
    # the robots of earlier runs for this scene keep their entries (their tasks read SPEC["robots"][key])
    old = existing_robots(spec_path)
    kept = {k: v for k, v in old.items() if k not in robots}
    if kept:
        print(f"  kept the standing poses of {', '.join(kept)} (earlier tasks of this scene)")
    if not write_generated(spec_path, spec_source(args, spec, robots, poses, joints, kept), args.force):
        # edited by hand: only the robots it lacks are added (the rest of the file is left as it is)
        missing = [k for k in robots if k not in old]
        if missing:
            add = spec_source(args, spec, missing, poses, joints).split('    "robots": {\n', 1)[1].rsplit("    },\n}", 1)[0]
            text = open(spec_path).read()
            i = text.index('"robots": {') + len('"robots": {')
            i = text.index("\n", i) + 1
            open(spec_path, "w").write(text[:i] + add + text[i:])
            print(f"  added {', '.join(missing)} to the edited {os.path.relpath(spec_path, REPO)}")
    commands = []
    for key in robots:
        prof = PROFILES[key]
        task_id = f"Isaac-{args.name}-{prof['suffix']}-Joint"
        module = f"{name_s}_{key.replace('-', '_')}"
        cls = camel(args.name) + camel(prof["suffix"]) + "EnvCfg"
        ref_mod, ref_cls = prof["ref"].split(":")
        pkg_dir = USD_TASKS_DIR
        env_body = (
            f'"""{task_id}: USD scene {args.name} + the robot setup of {ref_cls}.\n\n'
            f'The robot standing pose is set in tasks/common_scene/{spec_mod}.py (SPEC["robots"]["{key}"])."""\n\n'
            "from isaaclab.utils import configclass\n\n"
            "from tasks.common_scene.usd_scene import apply_usd_task\n"
            f"from tasks.common_scene.{spec_mod} import SPEC\n"
            f"from {ref_mod} import {ref_cls} as _ReferenceEnvCfg\n\n\n"
            "@configclass\n"
            f"class {cls}(_ReferenceEnvCfg):\n"
            "    def __post_init__(self):\n"
            "        super().__post_init__()\n"
            f'        apply_usd_task(self, SPEC, "{key}")\n')
        init_body = (
            "import gymnasium as gym\n\n"
            "from . import env_cfg\n\n"
            "gym.register(\n"
            f'    id="{task_id}",\n'
            '    entry_point="isaaclab.envs:ManagerBasedRLEnv",\n'
            f'    kwargs={{"env_cfg_entry_point": env_cfg.{cls},\n'
            f'            "unitree": {{"robot_type": "{prof["robot_type"]}", "end_effector": "{key.split("-", 1)[1]}"}}}},\n'
            "    disable_env_checker=True,\n"
            ")\n")
        write_generated(os.path.join(pkg_dir, module, "env_cfg.py"), env_body, args.force)
        write_generated(os.path.join(pkg_dir, module, "__init__.py"), init_body, args.force)
        hand = f" {prof['hand']}" if prof["hand"] else ""
        commands.append((key, task_id, f"python sim_main.py --device cuda --task {task_id}{hand} --robot_type {prof['robot_type']}"))
    return spec_path, commands


# ---------------------------------------------------------------------- main
# Physics settings the scene repair tries when the scene check finds props that fall / tip over / slide, in this order
# (arguments of tasks.common_scene.usd_scene.stabilize_scene_physics, merged onto the spec's physics_fixes). The
# defaults suit most scenes; these are the choices that were better for some scene before:
SCENE_REPAIRS = [
    ({"hull_facet_points": 6}, "prop hulls keep 6 instead of 12 points per flat face (more points for curved sides)"),
    ({"box_min_size": 2.0}, "shelf boards / table tops keep their authored hull (only floor / walls collide as boxes)"),
    ({"hull_facet_points": 0}, "prop hulls reduced by PhysX itself"),
    ({"hull_flat_base": False}, "prop hulls keep their uneven bottom (no flat base added)"),
    ({"merge_welded": False}, "props of several welded bodies (bottle + cap) stay jointed bodies with SDF colliders"),
    ({"convex_sdf_props": False}, "props keep their SDF colliders"),
]
# the defaults of those arguments (tasks.common_scene.usd_scene.stabilize_scene_physics): a spec that pins other values
# is first tried with the defaults again
PHYSICS_DEFAULTS = {"box_min_size": 0.0, "hull_facet_points": 12, "convex_sdf_props": True, "merge_welded": True,
                    "hull_flat_base": True, "hull_hug": 0.32}
PROP_FAILS = ("CHECK FAIL scene props", "CHECK FAIL standing scene props", "CHECK FAIL no NaN in the scene")


def check_metrics(stdout: str):
    """The CHECK_JSON numbers of a check.py run (None if it printed none)."""
    for line in stdout.splitlines():
        if line.startswith("CHECK_JSON "):
            try:
                return json.loads(line[len("CHECK_JSON "):])
            except ValueError:
                return None
    return None


def repair_score(m) -> tuple:
    """Smaller is better: NaN, props that fell / were knocked over / tipped / did not come back on a reset, props
    that moved more than 2 cm, props that rock in place, the largest drift [mm], props that creep."""
    if not m:
        return (10 ** 9,)
    return (m.get("nan", 0), m.get("fell", 0) + m.get("knocked_over", 0) + m.get("toppled_run", 0) + m.get("reset_lost", 0),
            m.get("moved_2cm", 0), m.get("rocking", 0), int(round(1000 * m.get("max_drift", 0.0))), m.get("creeping", 0))


def describe_metrics(m) -> str:
    if not m:
        return "check failed to run"
    return (f"{m.get('fell', 0)} fell + {m.get('knocked_over', 0)} knocked over while settling, {m.get('toppled_run', 0)} "
            f"tipped + {m.get('moved_2cm', 0)} moved > 2 cm in the run (largest {100 * m.get('max_drift', 0.0):.1f} cm), "
            f"{m.get('rocking', 0)} rocking in place, {m.get('creeping', 0)} creeping, {m.get('nan', 0)} NaN")


def write_physics_fixes(spec_path: str, fixes: dict, note: str) -> bool:
    """Set SPEC["physics_fixes"] in a generated scene spec (one line after "scene_usd"; an existing one-line entry is
    replaced). False if the file has no such place (hand-written spec: printed for the user instead)."""
    lines = open(spec_path, encoding="utf-8").read().split("\n")
    new = f'    "physics_fixes": {fixes!r},  # {note}'
    for i, l in enumerate(lines):
        if l.strip().startswith('"physics_fixes":'):
            if not l.rstrip().split("#")[0].rstrip().endswith(","):
                return False  # spans several lines: not ours to rewrite
            lines[i] = new
            break
    else:
        at = next((i for i, l in enumerate(lines) if l.strip().startswith('"scene_usd":')), None)
        if at is None:
            return False
        lines.insert(at + 1, new)
    with open(spec_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--usd", default=None, help="scene USD (.usd/.usda/.usdc); files it references are copied too")
    ap.add_argument("--recheck", default=None, metavar="TASK_ID",
                    help="do not generate anything: run the scene check, scene repair and collider trials of an existing "
                         "task (e.g. Isaac-Supermarket-Shopping-Assistant-G1D-Dex1-Joint); what they find is written "
                         "into its scene spec (physics_fixes)")
    ap.add_argument("--name", default=None, help="task name part (default: Scene-<usd file name>) -> Isaac-<name>-R1A7D-Dex1-Joint")
    ap.add_argument("--robots", default=",".join(PROFILES), help=f"comma-separated, from: {', '.join(PROFILES)}")
    ap.add_argument("--robot-pose", type=lambda s: floats(s, 3), default=None,
                    help="x,y,yaw_deg robot standing pose (scene coordinates); default: RobotBase marker, else a free spot")
    ap.add_argument("--robot-poses", default=None,
                    help='per robot pose (JSON): {"g1d-dex1": {"x": 1.0, "y": 2.0, "yaw": 90, "joint_pos": {"LZ_mt_Joint": 0.1}}}; '
                         "overrides --robot-pose for these robots (the launcher's scene picker writes it)")
    ap.add_argument("--dome-light", type=float, default=None, help="dome light intensity (default: 0 if the scene has lights, else 1000)")
    ap.add_argument("--dome-color", type=lambda s: floats(s, 3), default=None, help="r,g,b dome light color 0..1 (default 0.75,0.75,0.75)")
    ap.add_argument("--scene-lights", type=float, default=1.0,
                    help="intensity factor of the scene's own lights (default 1; 0 switches them off)")
    ap.add_argument("--ambient-light", type=float, default=None,
                    help="renderer ambient light intensity (default: renderer default 1.0; 0: only the scene's lights / dome light)")
    ap.add_argument("--robot-metallic", action="store_true",
                    help="keep the metallic robot finish of the reference task (needs an open dome light to reflect)")
    ap.add_argument("--force", action="store_true", help="overwrite generated files edited by hand")
    ap.add_argument("--dry-run", action="store_true", help="analyze only, write nothing")
    ap.add_argument("--check", action="store_true", help="run each task headless, check it and render a preview")
    ap.add_argument("--check-device", default="cuda", help="physics device of the checks (default cuda: GPU)")
    ap.add_argument("--no-scene-check", action="store_true",
                    help="skip the scene physics check of the first task (props at rest, no NaN; ~2-4 min on GPU)")
    ap.add_argument("--physics-fixes", default="",
                    help="JSON: SPEC[\"physics_fixes\"] of the generated scene spec to start from (arguments of "
                         "stabilize_scene_physics; default: none - its defaults)")
    ap.add_argument("--no-scene-repair", action="store_true",
                    help="when the scene check finds props that fall / tip over / slide: do not try other physics "
                         "settings (default: up to --repair-tries of them are checked and the best is written into "
                         "the scene spec as SPEC[\"physics_fixes\"])")
    ap.add_argument("--repair-tries", type=int, default=4, help="physics settings the scene repair may try (default 4)")
    ap.add_argument("--allow-download", action="store_true",
                    help="download the scene's sub-assets referenced by http(s) URLs (else: exit 3 and report them)")
    args = ap.parse_args()
    if args.recheck:
        import glob
        import runpy

        spec_path = None
        for f in sorted(glob.glob(os.path.join(REPO, "tasks", "common_scene", "usd_scene_*.py"))):
            try:
                name = runpy.run_path(f)["SPEC"].get("name")
            except Exception:  # noqa: BLE001
                continue
            if name and args.recheck.startswith(f"Isaac-{name}-") and len(name) > len(getattr(args, "_n", "")):
                spec_path, args._n = f, name
        if spec_path is None:
            ap.error(f"--recheck: no scene spec (tasks/common_scene/usd_scene_*.py) belongs to {args.recheck}")
        check_tasks(args, [(None, args.recheck, "")], spec_path)
        return
    if not args.usd:
        ap.error("--usd is required (or --recheck TASK_ID)")

    usd = os.path.abspath(os.path.expanduser(args.usd))
    src = wrapped_scene(usd)
    if src != usd:
        print(f"  {os.path.relpath(usd, REPO)} is a scene imported before: using the scene it references, "
              f"{os.path.relpath(src, REPO)}")
        usd = src
    args.usd = usd
    if args.name is None:
        args.name = "Scene-" + camel(os.path.splitext(os.path.basename(usd))[0])
    robots = [r.strip() for r in args.robots.split(",") if r.strip()]
    for r in robots:
        if r not in PROFILES:
            raise SystemExit(f"unknown robot {r!r}; choose from {', '.join(PROFILES)}")

    if not os.path.isfile(usd):
        raise SystemExit(f"USD 文件不存在: {usd}")
    # sub-assets on the network (http(s) URLs in the scene's layers): reported; downloaded only when allowed
    stage("remote", "检查场景依赖的文件", 5)
    from tools.usd_task import remote as R
    from pxr import UsdUtils

    try:
        local_layers = [os.path.abspath(l.realPath) for l in UsdUtils.ComputeAllDependencies(usd)[0] if l.realPath]
    except Exception:  # noqa: BLE001
        local_layers = [usd]
    net = R.find_remote(local_layers)
    print("REMOTE_JSON " + json.dumps({"count": len(net["urls"]), "hosts": net["hosts"], "examples": net["urls"][:5],
                                       "unsupported": net["unsupported"][:20], "allowed": bool(args.allow_download)}), flush=True)
    for u in net["unsupported"][:5]:
        print(f"  ! {u}: not downloadable (only http / https; omniverse:// needs a Nucleus server)")
    prepared = None
    analyze_usd = usd
    if net["urls"]:
        hosts = ", ".join(f"{h} ({n})" for h, n in net["hosts"].items())
        if not args.allow_download:
            msg = (f"[create_usd_task] the scene references {len(net['urls'])} sub-assets on the network ({hosts}); "
                   "they are downloaded with --allow-download")
            if args.dry_run:
                print(msg + " - this analysis does not include them")
            else:
                print(msg, flush=True)
                sys.exit(3)
        elif not args.dry_run:  # download first: the analysis then sees the whole scene
            print(f"  downloading the network sub-assets ({hosts}) ...", flush=True)
            stage("download", "下载网络子资产", 10)
            prepared = prepare_scene(usd, args.name, net)
            analyze_usd = prepared["copied_usd"]
    stage("analyze", "分析场景（地面、障碍物、工作台）", 20 if not args.dry_run else 30)
    try:
        info = analyze(analyze_usd)
    except Exception as e:  # noqa: BLE001  (e.g. not a USD file, a broken layer)
        raise SystemExit(f"无法打开 USD {usd}: {str(e).strip().splitlines()[-1][:300]}")
    print(report(info))
    scale, yup = info.meters_per_unit, info.up_axis == "Y"
    if abs(scale - 1.0) > 1e-6 or yup:
        print(f"  the scene is scaled / rotated to metres, Z up (metersPerUnit {scale}, upAxis {info.up_axis}); "
              "robot poses are in metres, Z up")

    # --- robot pose
    marker = info.markers.get("RobotBase")
    stage("poses", "计算机器人站位", 45 if not args.dry_run else 70)
    given = robot_poses_arg(args.robot_poses, robots)
    poses, joints, cands = {}, {}, None
    for key in robots:
        kind = PROFILES[key]["kind"]
        base = KIND[kind]["base"]
        best = None
        if key in given:
            g = given[key]
            pose, src = (g["x"], g["y"], math.radians(g["yaw"])), "--robot-poses"
            if g.get("joint_pos"):
                joints[key] = {**KIND[kind]["joints"], **g["joint_pos"]}
        elif args.robot_pose:
            pose, src = (args.robot_pose[0], args.robot_pose[1], math.radians(args.robot_pose[2])), "--robot-pose"
        elif marker:
            pose, src = (marker[0].center[0], marker[0].center[1], marker[1]), "RobotBase marker"
        else:
            if cands is None:  # best standing pose at a work surface (tools/usd_task/topview.py)
                try:
                    from tools.usd_task.topview import compute

                    cands = compute(info, sorted({PROFILES[r]["kind"] for r in robots}))[1]
                except Exception as e:
                    print(f"  ! no work surface search ({e})")
                    cands = []
            ok = [c for c in cands if c["type"] == "surface" and c["poses"][kind]["ok"]]
            best = max(ok, key=lambda c: c["poses"][kind]["score"], default=None)
        if best is not None:
            bp = best["poses"][kind]
            pose = (bp["x"], bp["y"], math.radians(bp["yaw"]))
            joints[key] = bp["joint_pos"]
            src = (f"facing the work surface at ({best['anchor'][0]:.2f}, {best['anchor'][1]:.2f}), height "
                   f"{best['surface_z']:.2f} m, score {bp['score']}; lift {bp['joint_pos']}")
        elif key not in given and not args.robot_pose and not marker:
            # no work surface: the best open floor spot in the scene's rooms (topview), else near the scene middle
            floor = [c for c in cands or [] if c["type"] == "floor" and c["poses"][kind]["ok"]]
            fb = max(floor, key=lambda c: c["poses"][kind]["score"], default=None)
            spot = (fb["poses"][kind]["x"], fb["poses"][kind]["y"]) if fb else free_spot(info, base)
            if spot is None:
                raise SystemExit(f"[create_usd_task] no free floor spot within {SEARCH_RADIUS:.0f} m of the scene middle - "
                                 "give one with --robot-pose x,y,yaw_deg (or put a prim named RobotBase into the USD)")
            if fb:
                pose, src = (spot[0], spot[1], math.radians(fb["poses"][kind]["yaw"])), "open floor spot in the scene (no work surface)"
            else:
                pose, src = (spot[0], spot[1], 0.0), "free floor spot near the middle of the scene"
        # (poses from the work surface search / the launcher's picker are checked per height band there: the base may
        # reach under a table top, which this full-height box check would report)
        hits = [] if best is not None or key in given else info.obstacles(footprint(pose[0], pose[1], pose[2], base, margin=0.02))
        warn = f"  ! overlaps {info.rel(hits[0].path)}" if hits else ""
        print(f"  {key:13s} at ({pose[0]:.2f}, {pose[1]:.2f}), yaw {math.degrees(pose[2]):.0f} deg ({src}){warn}")
        if key in joints:  # only the robot's own editable joints, within their limits
            limits = {j: (lo, hi) for j, lo, hi in KIND[kind].get("lift") or []}
            joints[key] = {j: round(min(max(float(joints[key].get(j, v)), limits.get(j, (-9, 9))[0]), limits.get(j, (-9, 9))[1]), 3)
                           for j, v in KIND[kind]["joints"].items()}
        poses[key] = pose

    spec = {
        "scene_usd": None,  # set below (the shared copy of the scene, scene_store)
        "scene_scale": [scale] * 3 if abs(scale - 1.0) > 1e-6 else None,
        "scene_rot": [0.7071068, 0.0, 0.0, 0.7071068] if yup else [0.0, 0.0, 0.0, 1.0],
        "scene_pos": [0.0, 0.0, round(-info.floor_z, 4)],
        "floor_z": info.floor_z,
        "ground": not info.has_floor,
        "dome_light": args.dome_light if args.dome_light is not None else (0.0 if info.lights else 1000.0),
        "dome_color": [round(min(max(c, 0.0), 1.0), 3) for c in (args.dome_color or (0.75, 0.75, 0.75))],
        "scene_lights": max(args.scene_lights, 0.0),
        "ambient_light": max(args.ambient_light, 0.0) if args.ambient_light is not None else None,
        "robot_metallic": bool(args.robot_metallic),
        "render_settings": scene_render_settings(usd),  # reported only (the task reads them from the scene copy)
        "n_lights": info.lights,
    }
    if spec["render_settings"]:
        print(f"  render settings of the scene (read from the copy and applied when the task starts): "
              + ", ".join(f"{k}={v}" for k, v in spec["render_settings"].items()))
    ambient = spec["ambient_light"]
    print(f"  lighting: dome light {spec['dome_light']:g}" + (f" color {spec['dome_color']}" if spec["dome_light"] > 0 else "")
          + f", scene lights ({info.lights}) " + ("off" if spec["scene_lights"] <= 0 else f"x{spec['scene_lights']:g}")
          + ", renderer ambient light " + ("default" if ambient is None else f"{ambient:g}"))
    if spec["dome_light"] <= 0 and (spec["scene_lights"] <= 0 or not info.lights) and ambient == 0:
        print("  ! no light at all (no dome light, no scene lights, no ambient light): the scene will render black")
    if args.dry_run:
        return

    stage("copy", "复制场景资源", 55)
    p = prepared or prepare_scene(usd, args.name, None)
    dest, copied_usd, external, unresolved = p["dest"], p["copied_usd"], p["external"], p["unresolved"]
    spec["scene_usd"] = os.path.relpath(os.path.join(dest, "scene_isaaclab.usda"), REPO)
    self_contained = not p.get("outside")
    for u in unresolved:
        print(f"  ! unresolved reference in the USD: {u}")
    write_wrapper(os.path.join(dest, "scene_isaaclab.usda"), "./" + os.path.relpath(copied_usd, dest), info)
    print(f"  wrote {os.path.relpath(os.path.join(dest, 'scene_isaaclab.usda'), REPO)}")

    stage("write", "写入任务文件", 75)
    spec_path, commands = generate(args, spec, robots, poses, joints)
    # preview images of the launcher's task list (img/tasks/<task>.jpg): a top view of the standing place right away
    # (no simulator); --check replaces it with a rendered view. An existing image is kept unless --force.
    thumbs = [(key, t) for key, t, _ in commands
              if args.force or not os.path.isfile(os.path.join(REPO, "img", "tasks", f"{t}.jpg"))]
    if thumbs:
        stage("preview", "生成预览图", 85)
        try:
            from tools.usd_task.topview import thumbnail, visual_triangles

            tris, cols = visual_triangles(info, 1.7)
            for key, task_id in thumbs:
                out = os.path.join(REPO, "img", "tasks", f"{task_id}.jpg")
                thumbnail(tris, cols, poses[key], PROFILES[key]["kind"], out)
                print(f"  wrote {os.path.relpath(out, REPO)} (top view preview; --check renders one)")
        except Exception as e:  # noqa: BLE001 - only the preview image
            print(f"  ! no preview image ({e})")
    if args.physics_fixes:
        fx = json.loads(args.physics_fixes)
        if not isinstance(fx, dict):
            raise SystemExit("--physics-fixes: a JSON object")
        if not write_physics_fixes(spec_path, fx, "given with --physics-fixes"):
            print(f"  ! --physics-fixes not written: no place for it in {os.path.relpath(spec_path, REPO)}")
    rel = os.path.relpath(spec_path, REPO)
    line = next((i + 1 for i, l in enumerate(open(spec_path)) if '"robots": {' in l), 1)
    print("\nRun:")
    for _, _, c in commands:
        print("  " + c)
    print(f"\nRobot standing pose: edit {rel}:{line}  (SPEC[\"robots\"][<robot>]: pos [x, y, z], yaw_deg, joint_pos)")
    print("  or re-run with --robot-pose x,y,yaw_deg --force, or put a prim named RobotBase into the USD.")
    print("RESULT_JSON " + json.dumps({"tasks": [t for _, t, _ in commands], "spec": rel, "spec_line": line,
                                         "scene_dir": os.path.relpath(dest, REPO), "self_contained": self_contained,
                                         "outside": (p.get("outside") or [])[:10], "missing_assets": unresolved[:10],
                                         "poses": {k: [round(v[0], 3), round(v[1], 3), round(math.degrees(v[2]), 1)]
                                                   for k, v in poses.items()}}))
    check_tasks(args, commands, spec_path)


def run_check(args, task_id, extra, fix=None):
    """One headless tools/usd_task/check.py run of a task (``fix``: physics_fixes merged onto the spec's)."""
    cmd = [sys.executable, os.path.join(REPO, "tools", "usd_task", "check.py"), "--task_name", task_id,
           "--device", args.check_device, "--viz", "none", *extra]
    if fix:
        cmd += ["--fix", json.dumps(fix)]
    return subprocess.run(cmd, capture_output=True, text=True, env={**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES"})


COLLIDER_FLIP = {"hull": "sdf", "sdf": "hull"}


def collider_trials(args, task_id, extra, spec_path, metrics, fix, rounds: int = 2):
    """Convex hull or SDF, decided by measurement: every product the scene check found not at rest (rocking, moved,
    tipped, fell) is run with the other collider; per product the one with fewer copies not at rest is kept, then the
    combination is run once more and only taken if that run is no worse than before. The result is written into the
    scene spec (SPEC physics_fixes "prop_colliders"). ``metrics`` / ``fix``: the CHECK_JSON numbers and the
    physics_fixes (on top of the spec's) of the check just done."""
    import runpy

    try:
        base = dict(runpy.run_path(spec_path)["SPEC"].get("physics_fixes") or {})
    except Exception:  # noqa: BLE001
        base = {}
    rel = os.path.relpath(spec_path, REPO)
    current = dict((base.get("prop_colliders") or {}))
    start = dict(current)
    cur = metrics
    tried = set(current)
    both = []  # products that rest with neither collider
    for rnd in range(rounds):
        kinds = cur.get("problem_kinds") or {}
        cand = {pat: COLLIDER_FLIP[e["collider"]] for pat, e in kinds.items() if e.get("collider") in COLLIDER_FLIP and pat not in tried}
        if not cand:
            break
        print(f"\nCollider trial {rnd + 1}: {len(cand)} products do not rest ({sum(kinds[p]['n'] for p in cand)} props); "
              f"running them with the other collider ({task_id}, {args.check_device}) ...")
        stage("check", f"碰撞体试验 {rnd + 1}：{len(cand)} 种未静止的商品换另一种碰撞体（凸包 / SDF）实测", 95 + rnd)
        m1 = check_metrics(run_check(args, task_id, extra, {**fix, "prop_colliders": {**current, **cand}}).stdout)
        tried |= set(cand)
        if not m1:
            print("  the trial run failed: the colliders are left as they are.")
            break
        keep = {}
        for pat, other in sorted(cand.items(), key=lambda kv: -kinds[kv[0]]["n"]):
            n0, n1 = kinds[pat]["n"], (m1.get("problem_kinds") or {}).get(pat, {}).get("n", 0)
            better = n1 < n0
            if better:
                keep[pat] = other
            elif n1 >= n0 > 0:
                both.append(pat)
            print(f"    {pat}: {kinds[pat]['collider']} {n0} of {kinds[pat]['of']} not at rest ({', '.join(kinds[pat]['why'])}), "
                  f"{other} {n1} -> {'takes ' + other if better else 'keeps ' + kinds[pat]['collider']}")
        if not keep:
            continue
        if keep == cand:
            m2 = m1  # exactly this combination was measured
        else:
            print(f"  Verifying the {len(keep)} changes together ...")
            stage("check", f"碰撞体试验 {rnd + 1}：验证选定的 {len(keep)} 种碰撞体", 96 + rnd)
            m2 = check_metrics(run_check(args, task_id, extra, {**fix, "prop_colliders": {**current, **keep}}).stdout)
        if m2 and repair_score(m2) <= repair_score(cur):
            current, cur = {**current, **keep}, m2
            print(f"  Verified: {describe_metrics(m2)}")
        else:
            print(f"  The verification run is worse ({describe_metrics(m2)}): these changes are not taken.")
    if current != start:
        fixes = {k: v for k, v in {**base, **fix, "prop_colliders": current}.items() if PHYSICS_DEFAULTS.get(k, object()) != v}
        note = f"colliders measured by the scene check {time.strftime('%Y-%m-%d')}"
        if write_physics_fixes(spec_path, fixes, note):
            print(f"  Written to {rel}: \"physics_fixes\": {fixes!r}")
        else:
            print(f"  Add to SPEC in {rel}: \"physics_fixes\": {fixes!r}")
    left = cur.get("problem_kinds") or {}
    if left:
        print(f"  Still not at rest: " + "; ".join(
            f"{e['n']} x {pat} ({', '.join(e['why'])}; {'with hull and with SDF' if pat in tried else e['collider']})"
            for pat, e in list(left.items())[:10]) + (f"; ... ({len(left)} products)" if len(left) > 10 else ""))
    elif current != start or metrics.get("problem_kinds"):
        print("  Every product rests now.")
    print("RESULT_JSON " + json.dumps({"collider_trials": {"prop_colliders": current, "changed": current != start,
                                                              "after": {k: v for k, v in cur.items() if k != "problem_kinds"},
                                                              "still_moving": list(left)[:40]}}))
    return current, cur


def check_tasks(args, commands, spec_path):
    """The headless checks after generating (or --recheck): scene physics, scene repair, collider trials."""
    if args.check:  # every task: robot + scene, rendered preview
        runs = [(task_id, ["--steps", "200"]) for _, task_id, _ in commands]
        title = "无界面检查任务 {i}/{n}：{t}（每个约 1–2 分钟）"
    elif not args.no_scene_check and commands:  # the scene once (the robots share its physics), no preview
        runs = [(commands[0][1], ["--steps", "1000", "--preview", "none"])]
        title = "检查场景物理 {t}（GPU 1000 步，约 2–4 分钟）"
    else:
        runs = []
    if runs:
        print("\nChecking the tasks (headless) ..." if args.check else
              f"\nChecking the scene physics (headless, {args.check_device}) with {runs[0][0]} ...")
    for i, (task_id, extra) in enumerate(runs):
        stage("check", title.format(i=i + 1, n=len(runs), t=task_id), 90 + int(10 * i / len(runs)))
        r = subprocess.run([sys.executable, os.path.join(REPO, "tools", "usd_task", "check.py"), "--task_name", task_id,
                            "--device", args.check_device, "--viz", "none", *extra], capture_output=True, text=True,
                           env={**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES"})
        lines = [l for l in r.stdout.splitlines() if l.startswith("CHECK") and not l.startswith("CHECK_JSON")]
        first_metrics = check_metrics(r.stdout)
        prop_fail = any(l.startswith(PROP_FAILS) for l in lines)
        # renderer material / asset errors (an MDL that does not compile renders red, a missing texture plain)
        log = r.stdout + r.stderr
        bad = [l.strip() for l in log.splitlines() if ("MDLC" in l and "error" in l) or "Unable to find SdrShaderNode" in l
               or "Could not open asset" in l or "Failed to open texture" in l]
        if bad:
            lines.insert(0, f"CHECK FAIL {len(bad)} material / asset errors in the run, e.g. {bad[0][-220:]}")
            lines = [l.replace("CHECK PASSED", "CHECK PROBLEMS FOUND") for l in lines]
        else:
            lines.insert(0, "CHECK ok   materials / assets: no renderer errors")
        if any(l.startswith("CHECK FAIL scene props") or l.startswith("CHECK FAIL no NaN in the scene") for l in lines):
            lines.append("CHECK info props that fall / slide: give the furniture box colliders (SPEC box_colliders) or "
                         f"move the props (SPEC prop_offsets) in {os.path.relpath(spec_path, REPO)}")
        print(f"  {task_id}:")
        for l in lines or [f"CHECK failed to run (exit {r.returncode}): " + (r.stderr.strip().splitlines() or ['?'])[-1]]:
            print("    " + l[6:])
        # scene repair: other physics settings for props that fall / tip over / slide (once per scene)
        if prop_fail and i == 0 and not args.check and not args.no_scene_repair and args.repair_tries > 0:
            import runpy

            try:
                base = dict(runpy.run_path(spec_path)["SPEC"].get("physics_fixes") or {})
            except Exception:  # noqa: BLE001 - a spec that cannot be read alone: start from the defaults
                base = {}
            now = {**PHYSICS_DEFAULTS, **base}  # the settings in effect
            pinned = {k: v for k, v in PHYSICS_DEFAULTS.items() if k in base and base[k] != v}
            tries = ([(pinned, "the default physics settings instead of the ones the spec pins")] if pinned else []) + [
                (fx, why) for fx, why in SCENE_REPAIRS if any(now.get(k) != v for k, v in fx.items())]
            tries = tries[:args.repair_tries]
            print(f"\nScene repair: the props do not rest with the present physics settings ({describe_metrics(first_metrics)}).")
            print(f"  Trying {len(tries)} other settings ({task_id}, {args.check_device}, about as long as the check each):")
            best = (repair_score(first_metrics), None, None, first_metrics)
            for k, (fx, why) in enumerate(tries):
                stage("check", f"场景修复 {k + 1}/{len(tries)}：{why}", 92 + int(7 * k / max(1, len(tries))))
                rr = subprocess.run([sys.executable, os.path.join(REPO, "tools", "usd_task", "check.py"), "--task_name", task_id,
                                     "--device", args.check_device, "--viz", "none", *extra, "--fix", json.dumps(fx)],
                                    capture_output=True, text=True, env={**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES"})
                m = check_metrics(rr.stdout)
                passed = m is not None and not any(l.startswith(PROP_FAILS) for l in rr.stdout.splitlines())
                print(f"    {k + 1}. {why}: {describe_metrics(m)}{' -> passes' if passed else ''}")
                if repair_score(m) < best[0]:
                    best = (repair_score(m), fx, why, m)
                if passed:
                    break
            if best[1] is None:
                print("  None is better than the present settings: the spec is left as it is. The props listed above "
                      f"need a manual fix (SPEC box_colliders / prop_offsets in {os.path.relpath(spec_path, REPO)}).")
            else:
                fixes = {k: v for k, v in {**base, **best[1]}.items() if PHYSICS_DEFAULTS.get(k, object()) != v}
                still = repair_score(best[3])[:2] != (0, 0) or best[3].get("max_drift", 0.0) >= 0.10
                note = f"scene repair {time.strftime('%Y-%m-%d')}: {best[2]}"
                if write_physics_fixes(spec_path, fixes, note):
                    print(f"  Written to {os.path.relpath(spec_path, REPO)}: \"physics_fixes\": {fixes!r}")
                else:
                    print(f"  Add to SPEC in {os.path.relpath(spec_path, REPO)}: \"physics_fixes\": {fixes!r}")
                print(f"  With it: {describe_metrics(best[3])}"
                      + (" - some props still do not rest: see the list above (SPEC box_colliders / prop_offsets)" if still else
                         " - the scene check passes"))
            print("RESULT_JSON " + json.dumps({"scene_repair": {"before": first_metrics, "after": best[3],
                                                                  "physics_fixes": best[1], "reason": best[2]}}))
            final_metrics, final_fix = best[3], dict(best[1] or {})
        else:
            final_metrics, final_fix = first_metrics, {}
        # collider trials: every product that does not rest is run with the other collider and the result verified
        if i == 0 and not args.check and not args.no_scene_repair and final_metrics:
            collider_trials(args, task_id, extra, spec_path, final_metrics, final_fix)



if __name__ == "__main__":
    main()
