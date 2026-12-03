# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Headless check of a generated USD task (tools/create_usd_task.py --check, or directly):

    python tools/usd_task/check.py --task_name Isaac-PickPlace-Mug-R1A7D-Dex1-Joint --device cpu --viz none

Runs the task without DDS for ~2 s and prints ``CHECK`` lines: no NaN, robot stable, the scene's articulations
(doors, drawers) not pushed by the robot; renders a preview (img/tasks/<task>.jpg, the README task images):

* ``--preview robot`` (default): seen from the front (across the table, 20 deg to the side, 25 deg from above);
  distance and aim are fitted so that the robot from 15 cm below its hands up (legs / base are behind the table)
  and the task objects fill ~94 % of the (square) image. ``Wholebody`` tasks: the whole robot
* ``--preview overview``: the task's overview camera (``world_camera``)
* ``--preview scene`` (default for tasks made from a USD scene, tools/create_usd_task.py): 4:3, from behind the
  robot's left shoulder looking at its work area, pulled in front of walls / furniture in between (the follow
  camera's occlusion handling, tools/follow_camera.py)
"""

import argparse
import math
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, REPO)
os.chdir(REPO)
os.environ.setdefault("PROJECT_ROOT", REPO)

from isaaclab.app import add_launcher_args, launch_simulation  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--task_name", required=True)
p.add_argument("--steps", type=int, default=200)
p.add_argument("--out", default=None, help="preview image (default img/tasks/<task>.jpg)")
p.add_argument("--preview", choices=["auto", "robot", "scene", "overview", "none"], default="auto",
               help="preview camera (see above); auto: scene for USD scene tasks, else robot")
p.add_argument("--fix", default="", help="JSON: stabilize_scene_physics arguments to try instead of the SPEC's "
                                         "(merged onto its physics_fixes); used by the scene repair of create_usd_task")
add_launcher_args(p)
a = p.parse_args()

import tasks  # noqa: E402,F401
from isaaclab_tasks.utils.parse_cfg import parse_env_cfg  # noqa: E402

cfg = parse_env_cfg(a.task_name, device=a.device, num_envs=1)
from isaaclab.sensors import CameraCfg  # noqa: E402
import isaaclab.sim as sim_utils  # noqa: E402

wc = getattr(cfg.scene, "world_camera", None)
usd_scene = type(cfg.scene).__name__ == "UsdTaskSceneCfg"
if a.fix:
    import functools
    import json as _json

    _sp = getattr(getattr(cfg.scene, "scene", None), "spawn", None)
    if _sp is not None and hasattr(_sp.func, "keywords"):
        _kw = dict(_sp.func.keywords)
        _kw["physics_fixes"] = {**(_kw.get("physics_fixes") or {}), **_json.loads(a.fix)}
        _sp.func = functools.partial(_sp.func.func, **_kw)
        print(f"CHECK info scene physics fixes tried: {_kw['physics_fixes']}", flush=True)
preview = a.preview if a.preview != "auto" else ("scene" if usd_scene else "robot")
preview = preview if (preview != "overview" or wc is not None) else "none"
PREVIEW_W, PREVIEW_H, PREVIEW_FOCAL, PREVIEW_APERTURE = (800, 600, 12.0, 20.955) if preview == "scene" else (640, 640, 14.0, 20.955)
if preview == "scene":
    cfg.sim.enable_scene_query_support = True  # occlusion check of the camera placement
if preview != "none":  # preview camera; "robot": moved in front of the robot once the scene has settled
    offset = (CameraCfg.OffsetCfg(pos=wc.offset.pos, rot=wc.offset.rot, convention=wc.offset.convention) if preview == "overview"
              else CameraCfg.OffsetCfg(pos=(0.0, 0.0, 3.0), rot=(0.0, 0.0, 0.0, 1.0), convention="ros"))
    cfg.scene.preview_camera = CameraCfg(
        prim_path="/World/envs/env_.*/preview_camera", height=PREVIEW_H, width=PREVIEW_W, data_types=["rgb"], update_period=0,
        spawn=sim_utils.PinholeCameraCfg(focal_length=PREVIEW_FOCAL, horizontal_aperture=PREVIEW_APERTURE, clipping_range=(0.05, 100.0)),
        offset=offset)
if wc is not None:
    cfg.scene.world_camera = None

with launch_simulation(cfg, a):
    import cv2
    import gymnasium as gym
    import numpy as np
    import torch

    import tasks.common_observations.camera_state as cs

    cs._camera_cache["write_interval_steps"] = 10 ** 9
    env = gym.make(a.task_name, cfg=cfg).unwrapped
    env.reset()
    T = lambda x: (x.torch if hasattr(x, "torch") else x)  # noqa: E731
    robot = env.scene["robot"]
    rt = "g1d" if "-G1D-" in a.task_name else "r1a7d" if "-R1A7D-" in a.task_name else "h2d" if "-H2D-" in a.task_name else "g129"
    prov = None
    if rt in ("g1d", "r1a7d", "h2d"):  # floating base is held by the action provider
        from action_provider.create_action_provider import create_action_provider

        a.action_source, a.robot_type, a.task = "dds", rt, a.task_name
        a.enable_dex1_dds = a.enable_dex3_dds = a.enable_inspire_dds = False
        prov = create_action_provider(env, a)
    zero = torch.zeros(env.action_space.shape, device=env.device)

    # scene articulations (doors, drawers, ...): their joints must not move while the robot stands still
    import omni.usd
    from pxr import Usd, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    from isaaclab_physx.physics.physx_manager import PhysxManager

    sim_view = PhysxManager.get_physics_sim_view()  # Isaac Lab's (warp) view
    scene_arts = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/envs/env_0/Scene")):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            try:
                v = sim_view.create_articulation_view(str(prim.GetPath()))
                if v.count > 0 and v.max_dofs > 0:
                    scene_arts.append((str(prim.GetPath()).split("/Scene/")[-1], v))
            except Exception as e:
                print(f"CHECK info cannot watch {prim.GetPath()}: {e}", flush=True)
    art_start = {n: torch.as_tensor(np.array(v.get_dof_positions().numpy())).clone() for n, v in scene_arts}
    # free props of the scene (dynamic rigid bodies outside articulations): they should stay at rest
    from tasks.common_scene.usd_scene import articulated_bodies

    arti_bodies = articulated_bodies(list(Usd.PrimRange(stage.GetPrimAtPath("/World/envs/env_0/Scene"), Usd.TraverseInstanceProxies())))
    prop_paths = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath("/World/envs/env_0/Scene"), Usd.TraverseInstanceProxies())
                  if p.HasAPI(UsdPhysics.RigidBodyAPI) and not p.GetAttribute("physics:kinematicEnabled").Get()
                  and p.GetAttribute("physics:rigidBodyEnabled").Get() is not False
                  and p.GetPath() not in arti_bodies]
    prop_view = None
    if prop_paths:
        try:
            prop_view = sim_view.create_rigid_body_view(prop_paths)
            prop_paths = list(prop_view.prim_paths)
            prop_start = np.array(prop_view.get_transforms().numpy()).reshape(-1, 7)[:, :3].copy()
        except Exception as e:
            print(f"CHECK info cannot watch the scene props: {e}", flush=True)
            prop_view = None

    if prop_view is not None:
        prop_start_q = np.array(prop_view.get_transforms().numpy()).reshape(-1, 7)[:, 3:].copy()
    start_root = T(robot.data.root_pos_w)[0].clone()
    rock_window = min(a.steps // 2, 300)  # the last steps: the props' poses at every step (rocking in place)
    rock_poses = []
    for k in range(a.steps):
        env.step(prov.get_action(env) if prov is not None else zero)
        if prop_view is not None and k >= a.steps - rock_window:
            rock_poses.append(np.array(prop_view.get_transforms().numpy(), dtype=np.float64).reshape(-1, 7))
    end_root = T(robot.data.root_pos_w)[0]
    ok = True
    metrics = {}  # numbers of the scene checks: CHECK_JSON line (create_usd_task compares physics settings by them)

    def check(cond, msg):
        global ok
        ok &= bool(cond)
        print(f"CHECK {'ok  ' if cond else 'FAIL'} {msg}", flush=True)

    check(bool(torch.isfinite(T(robot.data.joint_pos)).all()), "no NaN in the robot state")
    drift = float((end_root - start_root)[:2].norm())
    check(drift < 0.03, f"robot base stable: drift {drift * 100:.1f} cm")
    for n, v in scene_arts:
        end = torch.as_tensor(np.array(v.get_dof_positions().numpy())).reshape(-1)
        start = art_start[n].reshape(-1)
        d = (end - start).abs()
        names = getattr(v.shared_metatype, "dof_names", None) or [str(i) for i in range(v.max_dofs)]
        # a joint that moved towards the target of its own drive (a basket handle folding down) is the scene's
        # own motion, not the robot's
        try:
            tgt = torch.as_tensor(np.array(v.get_dof_position_targets().numpy())).reshape(-1)
            stiff = torch.as_tensor(np.array(v.get_dof_stiffnesses().numpy())).reshape(-1)
            driven = (stiff > 0) & ((end - tgt).abs() < (start - tgt).abs()) & (d <= (start - tgt).abs() + 1e-3)
        except Exception:  # noqa: BLE001 - no drive data
            driven = torch.zeros_like(d, dtype=torch.bool)
        for i in torch.nonzero(driven & (d >= 0.05)).reshape(-1).tolist():
            print(f"CHECK info scene {n}: {names[i]} moved {float(d[i]):.3f} towards its drive target "
                  f"{float(tgt[i]):.3f} (the scene's own motion)", flush=True)
        d = torch.where(driven, torch.zeros_like(d), d)
        j = int(d.argmax())
        check(float(d[j]) < 0.05, f"scene {n} not moved by the robot: largest joint change {float(d[j]):.3f} ({names[j]})")
    if prop_view is not None and prop_view.count:
        d = np.linalg.norm(np.array(prop_view.get_transforms().numpy()).reshape(-1, 7)[:, :3] - prop_start, axis=1)
        bad = [i for i in range(len(d)) if not np.isfinite(d[i])]
        for i in bad[:8]:
            print(f"CHECK info scene prop NaN: {prop_paths[i].split('/Scene/')[-1]}", flush=True)
        check(not bad, f"no NaN in the scene props ({len(bad)} of {prop_view.count})")
        d = np.where(np.isfinite(d), d, 0.0)
        order = d.argsort()[::-1]
        moved = [i for i in order if d[i] > 0.02]
        for i in moved[:8]:
            print(f"CHECK info scene prop moved {d[i] * 100:.1f} cm: {prop_paths[i].split('/Scene/')[-1]}", flush=True)
        check(float(d.max()) < 0.10, f"scene props at rest: {len(moved)} of {prop_view.count} moved more than 2 cm, "
                                     f"largest {float(d.max()) * 100:.1f} cm (props authored inside each other or "
                                     f"hanging over an edge fall / slide)")
        metrics.update(moved_2cm=len(moved), max_drift=round(float(d.max()), 4), nan=len(bad), props=int(prop_view.count))
        problem = {prop_paths[i]: "moved" for i in moved}  # prop path -> what is wrong with it (the per-kind report below)
        problem.update((prop_paths[i], "NaN") for i in bad)

        def short(path):
            return path.split("/Scene/")[-1]

        def kinds(ids):
            """'12 x Products/shelf/can_n01, 3 x ...' of the props ids (the numbered copies of one product together)."""
            import collections
            import re

            c = collections.Counter(re.sub(r"_\d+(?=/|$)", "", "/".join(short(prop_paths[i]).split("/")[:3])) for i in ids)
            return ", ".join(f"{n} x {k}" for k, n in c.most_common(5)) + (f", ... ({len(c)} kinds)" if len(c) > 5 else "")

        def tilt_deg(q0, q1):
            return np.degrees(2.0 * np.arccos(np.clip(np.abs(np.sum(q0 * q1, axis=1)), 0.0, 1.0)))

        # --- toppled while the robot only stood there (a position check alone misses a bottle that tips in place)
        q_end = np.array(prop_view.get_transforms().numpy()).reshape(-1, 7)[:, 3:]
        t_run = np.where(np.isfinite(d), tilt_deg(prop_start_q, q_end), 0.0)
        top = [i for i in np.argsort(-t_run) if t_run[i] > 30.0]
        check(not top, f"scene props upright during the run: {len(top)} tipped more than 30 deg"
                       + (f" ({kinds(top)})" if top else ""))
        metrics["toppled_run"] = len(top)
        problem.update((prop_paths[i], "tipped") for i in top)
        # --- slow creep: not a failure, but what an agent that measures a prop's position has to live with
        creep = [i for i in range(len(d)) if 0.002 < d[i] <= 0.02]
        print(f"CHECK info scene props creeping: {len(creep)} of {prop_view.count} moved 2 - 20 mm in "
              f"{a.steps * float(env.step_dt):.0f} s" + (f" ({kinds(creep)})" if creep else ""), flush=True)
        metrics["creeping"] = len(creep)
        # --- rocking in place: the path a prop travels / turns while its position hardly changes (a bottle on an SDF
        # collider or on an uneven hull base swings by degrees for ever; neither the drift nor the tilt at the end
        # shows it). Small angles from the vector part of the relative rotation (arccos of the dot product is noise)
        if len(rock_poses) >= 20:
            R = np.stack(rock_poses)
            span = (len(rock_poses) - 1) * float(env.step_dt)
            travel = np.linalg.norm(np.diff(R[:, :, :3], axis=0), axis=2).sum(0) / span
            v1, w1, v2, w2 = R[:-1, :, 3:6], R[:-1, :, 6:], R[1:, :, 3:6], R[1:, :, 6:]
            turn = np.degrees(2.0 * np.arcsin(np.clip(np.linalg.norm(w1 * v2 - w2 * v1 - np.cross(v1, v2), axis=2), 0.0, 1.0))).sum(0) / span
            net = np.linalg.norm(R[-1, :, :3] - R[0, :, :3], axis=1)
            # (a prop that travels somewhere - rolling off, falling - is counted above, not here)
            rock = [i for i in np.argsort(-turn) if np.isfinite(turn[i]) and np.isfinite(travel[i])
                    and (turn[i] > 2.0 or travel[i] > 0.002) and net[i] < 0.02]
            for i in rock[:6]:
                print(f"CHECK info scene prop rocking: {short(prop_paths[i])} turns {turn[i]:.0f} deg/s, travels "
                      f"{travel[i] * 1000:.0f} mm/s in place", flush=True)
            limit = max(10, prop_view.count // 50)
            check(len(rock) <= limit, f"scene props do not rock in place: {len(rock)} of {prop_view.count} keep moving at rest "
                                      f"(more than 2 deg/s or 2 mm/s over the last {span:.0f} s; allowed {limit})"
                                      + (f" ({kinds(rock)})" if rock else ""))
            metrics["rocking"] = len(rock)
            problem.update((prop_paths[i], "rocking") for i in rock)

        # --- what settling at start-up did (settle_scene): props that left their support or were knocked over.
        # The run above starts AFTER settling, so a bottle that fell off its shelf then is at rest now
        settle = getattr(env, "_usd_scene_settle", None)
        if settle is not None and len(settle["paths"]):
            s0, s1 = settle["start"], settle["end"]
            sd = np.linalg.norm(s1[:, :3] - s0[:, :3], axis=1)
            st = tilt_deg(s0[:, 3:], s1[:, 3:])
            fell = [i for i in range(len(sd)) if (s0[i, 2] - s1[i, 2] > 0.15 or sd[i] > 0.30) and np.isfinite(sd[i])]
            # knocked over: a prop that stood (clearly taller than wide as authored) and now lies
            from pxr import UsdGeom

            boxes = UsdGeom.BBoxCache(0, ["default", "render", "proxy", "guide"])
            lying = []
            for i in np.nonzero(st > 60.0)[0]:
                if i in fell:
                    continue
                size = boxes.ComputeUntransformedBound(stage.GetPrimAtPath(settle["paths"][i])).ComputeAlignedRange().GetSize()
                x, y, z, w = (float(v) for v in s0[i, 3:])
                R0 = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                               [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                               [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
                ext = np.abs(R0) @ np.array([size[0], size[1], size[2]], dtype=float)  # world extents as authored
                if ext[2] >= 1.5 * max(min(ext[0], ext[1]), 1e-6):
                    lying.append(int(i))
            names = settle["paths"]
            for i in sorted(fell, key=lambda k: -sd[k])[:6]:
                print(f"CHECK info scene prop fell while settling: {short(names[i])} moved {sd[i] * 100:.0f} cm "
                      f"(down {(s0[i, 2] - s1[i, 2]) * 100:.0f} cm)", flush=True)

            def kinds_s(ids):
                import collections
                import re

                c = collections.Counter(re.sub(r"_\d+(?=/|$)", "", "/".join(short(names[i]).split("/")[:3])) for i in ids)
                return ", ".join(f"{n} x {k}" for k, n in c.most_common(5)) + (f", ... ({len(c)} kinds)" if len(c) > 5 else "")

            check(not fell, f"scene props stay on their supports while settling: {len(fell)} of {len(names)} fell"
                            + (f" ({kinds_s(fell)})" if fell else ""))
            check(not lying, f"standing scene props stay upright while settling: {len(lying)} knocked over"
                             + (f" ({kinds_s(lying)})" if lying else ""))
            off = int((sd > 0.02).sum())
            print(f"CHECK info settling moved {off} of {len(names)} props more than 2 cm from their authored pose "
                  f"(largest {float(np.nanmax(sd)) * 100:.1f} cm): props authored above / inside their support, round "
                  f"props rolling into place", flush=True)
            metrics.update(fell=len(fell), knocked_over=len(lying), settle_moved_2cm=off)
            problem.update((names[i], "fell while settling") for i in fell)
            problem.update((names[i], "knocked over while settling") for i in lying)

        # --- the products that do not rest, with the collider they have now: the scene repair of create_usd_task
        # runs them with the other one (SDF <-> convex hull) and keeps what it measures to be at rest
        if problem:
            import re

            from pxr import UsdGeom

            def kind_pattern(path):
                """'Products/shelf/can_n01_*' of '.../Products/shelf/can_n01_07/Geometry/obj_00': the numbered copies."""
                parts = short(path).split("/")
                for k, q in enumerate(parts):
                    if re.search(r"_\d+$", q):
                        return "/".join(parts[:k] + [re.sub(r"_\d+$", "_*", q)])
                return short(path)

            def collider_of(path):
                types = set()
                body = stage.GetPrimAtPath(path)
                for q in Usd.PrimRange(body, Usd.TraverseInstanceProxies()):
                    if q != body and q.HasAPI(UsdPhysics.RigidBodyAPI):
                        continue
                    if q.HasAPI(UsdPhysics.CollisionAPI) and q.GetAttribute("physics:collisionEnabled").Get() is not False:
                        types.add(str(q.GetAttribute("physics:approximation").Get()) if q.IsA(UsdGeom.Mesh) else "shape")
                if types and types <= {"convexHull"}:
                    return "hull"
                return "sdf" if "sdf" in types else "other"

            boxes_w = UsdGeom.BBoxCache(0, ["default", "render", "proxy", "guide"])

            def holds_props(path):
                """Another prop starts inside this one's bounds: a crate / basket - a hull would fill it."""
                r = boxes_w.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
                if r.IsEmpty():
                    return False
                lo, hi = np.array(r.GetMin()), np.array(r.GetMax())
                inside = ((prop_start > lo) & (prop_start < hi)).all(axis=1)
                return bool(sum(1 for k in np.nonzero(inside)[0] if not prop_paths[k].startswith(path)) > 0)

            total = {}
            for q in prop_paths:
                total[kind_pattern(q)] = total.get(kind_pattern(q), 0) + 1
            kinds_bad = {}
            for q, why in problem.items():
                e = kinds_bad.setdefault(kind_pattern(q), {"n": 0, "of": total.get(kind_pattern(q), 0), "why": [], "example": q})
                e["n"] += 1
                if why not in e["why"]:
                    e["why"].append(why)
            for pat, e in kinds_bad.items():
                q = e.pop("example")
                e["collider"] = collider_of(q)
                if e["collider"] == "sdf" and holds_props(q):
                    e["collider"] = "sdf container"
            for pat, e in sorted(kinds_bad.items(), key=lambda kv: -kv[1]["n"])[:12]:
                print(f"CHECK info not at rest: {e['n']} of {e['of']} x {pat} ({', '.join(e['why'])}; collider: {e['collider']})",
                      flush=True)
            metrics["problem_kinds"] = dict(sorted(kinds_bad.items(), key=lambda kv: -kv[1]["n"])[:80])
        else:
            metrics["problem_kinds"] = {}

        # --- reset: the props must come back (reset_sim kind=object; every episode reset)
        try:
            from tasks.common_scene.usd_scene import restore_all_scene_props

            rest = getattr(env, "_usd_scene_rest", None)
            if rest is not None:
                n_back = restore_all_scene_props(env)
                for _ in range(60):
                    env.step(prov.get_action(env) if prov is not None else zero)
                now = np.array(prop_view.get_transforms().numpy()).reshape(-1, 7)[:, :3]
                order_ = {q: k for k, q in enumerate(rest["paths"])}
                ref = np.array([rest["rest"][order_[q], :3] if q in order_ else now[k] for k, q in enumerate(prop_paths)])
                rd = np.linalg.norm(now - ref, axis=1)
                lost = [i for i in range(len(rd)) if not np.isfinite(rd[i]) or rd[i] > max(0.05, 2.0 * d[i] + 0.02)]
                check(not lost, f"scene props come back on a reset: {n_back} put back, {len(lost)} not at their rest pose "
                                f"afterwards" + (f" ({kinds(lost)})" if lost else ""))
                metrics["reset_lost"] = len(lost)
        except Exception as e:  # noqa: BLE001
            print(f"CHECK info reset of the scene props not checked ({type(e).__name__}: {e})", flush=True)
    if preview == "robot":
        # frame the robot: its link origins seen from ``az`` around its heading and ``el`` above; distance and aim
        # are fitted so that the projected robot fills FILL of the image (link origins + MARGIN for the geometry)
        FILL, MARGIN = 0.94, 0.10
        bp = T(robot.data.body_pos_w)[0]
        hand_ids = [i for i, n in enumerate(robot.data.body_names)
                    if any(k in n.lower() for k in ("wrist", "hand", "dex", "link7")) or n.startswith(("lh_", "rh_"))]
        if "Wholebody" in a.task_name:  # walking tasks: no table in front, the whole robot
            az, el = math.radians(20.0), math.radians(15.0)
        else:
            # robot at a table: the part above its hands (legs / base / pedestal are behind the table) and the
            # task objects on the table, seen from the front (across the table) and from above
            if hand_ids:
                bp = bp[bp[:, 2] >= float(bp[hand_ids, 2].min()) - 0.15]
            objs = []
            for k in env.scene.keys():  # rigid objects (blocks, cylinder); not articulations (e.g. the cabinet)
                data = getattr(env.scene[k], "data", None) if k != "robot" else None
                pos = getattr(data, "root_pos_w", None)
                if pos is not None and not hasattr(data, "joint_pos"):
                    objs.append(T(pos)[0])
            print(f"CHECK info preview frames the robot and {len(objs)} task object(s)", flush=True)
            if objs:
                bp = torch.cat([bp, torch.stack(objs).to(bp.device)])
            # drawer scene: the cabinet stands between camera and robot, look over it
            az, el = math.radians(20.0), math.radians(40.0 if "Drawer" in a.task_name else 25.0)
        if "-Cylinder-" in a.task_name and "-R17A-" not in a.task_name:
            az = -az  # cylinder scene: the tall cylinder stands at the robot's left hand, look from its right side
        q = T(robot.data.root_quat_w)[0]
        x, y, z, w = (float(v) for v in q)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        dev = bp.device
        fwd = torch.tensor([math.cos(yaw), math.sin(yaw), 0.0], device=dev)
        left = torch.tensor([-math.sin(yaw), math.cos(yaw), 0.0], device=dev)
        up = torch.tensor([0.0, 0.0, 1.0], device=dev)
        view = fwd * math.cos(az) * math.cos(el) + left * math.sin(az) * math.cos(el) + up * math.sin(el)
        right = torch.linalg.cross(-view, up)
        right = right / right.norm()
        cam_up = torch.linalg.cross(right, -view)
        tx = math.tan(math.atan(PREVIEW_APERTURE / 2 / PREVIEW_FOCAL))  # half image width / focal length
        ty = tx * PREVIEW_H / PREVIEW_W
        target = (bp.min(0).values + bp.max(0).values) / 2
        span = float((bp.max(0).values - bp.min(0).values).norm())
        dist = 2.0 * span + 0.5
        for _ in range(12):  # fit: projected extent -> FILL of the image, centred
            eye = target + dist * view
            d = bp - eye
            zc = (d @ -view).clamp(min=0.05)
            xs = torch.cat([(d @ right - MARGIN) / zc, (d @ right + MARGIN) / zc]) / tx
            ys = torch.cat([(d @ cam_up - MARGIN) / zc, (d @ cam_up + MARGIN) / zc]) / ty
            cx, cy = float(xs.max() + xs.min()) / 2, float(ys.max() + ys.min()) / 2
            extent = max(float(xs.max() - xs.min()) / 2, float(ys.max() - ys.min()) / 2)
            target = target + right * cx * tx * dist + cam_up * cy * ty * dist
            dist = dist * extent / FILL
        cam = env.scene["preview_camera"]
        cam.set_world_poses_from_view((target + dist * view).unsqueeze(0), target.unsqueeze(0))
        for _ in range(3):
            env.step(prov.get_action(env) if prov is not None else zero)
        print(f"CHECK info preview camera {dist:.2f} m from the robot ({'whole robot' if 'Wholebody' in a.task_name else 'robot above the hands + task objects'})", flush=True)
    if preview == "scene":
        # frame the robot and its work area (in front of its hands) from behind its left shoulder: distance and aim
        # fitted so that they fill SCENE_FILL of the 4:3 image (the robot as large as possible, the counter / table
        # and the surroundings around it in view); a wall or furniture in between pulls the camera in
        SCENE_FILL, SCENE_MARGIN = 0.80, 0.10
        az, el = math.radians(35.0), math.radians(28.0)
        bp = T(robot.data.body_pos_w)[0]
        q = T(robot.data.root_quat_w)[0]
        x, y, z, w = (float(v) for v in q)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        dev = bp.device
        fwd = torch.tensor([math.cos(yaw), math.sin(yaw), 0.0], device=dev)
        left = torch.tensor([-math.sin(yaw), math.cos(yaw), 0.0], device=dev)
        up = torch.tensor([0.0, 0.0, 1.0], device=dev)
        hand_ids = [i for i, n in enumerate(robot.data.body_names)
                    if any(k in n.lower() for k in ("wrist", "hand", "dex", "link7")) or n.startswith(("lh_", "rh_"))]
        pts = [bp]
        if hand_ids:  # work area: 0.3 m in front of the hands, +-0.35 m, at hand height
            hc = bp[hand_ids].mean(0)
            pts.append(torch.stack([hc + fwd * d + left * l for d in (0.1, 0.4) for l in (-0.35, 0.35)]))
        pts = torch.cat(pts)
        view = -fwd * math.cos(az) * math.cos(el) + left * math.sin(az) * math.cos(el) + up * math.sin(el)
        right = torch.linalg.cross(-view, up)
        right = right / right.norm()
        cam_up = torch.linalg.cross(right, -view)
        tx = math.tan(math.atan(PREVIEW_APERTURE / 2 / PREVIEW_FOCAL))
        ty = tx * PREVIEW_H / PREVIEW_W
        target = (pts.min(0).values + pts.max(0).values) / 2
        dist = 2.0 * float((pts.max(0).values - pts.min(0).values).norm()) + 0.5
        for _ in range(12):  # fit: projected extent -> SCENE_FILL of the image, centred
            d = pts - (target + dist * view)
            zc = (d @ -view).clamp(min=0.05)
            xs = torch.cat([(d @ right - SCENE_MARGIN) / zc, (d @ right + SCENE_MARGIN) / zc]) / tx
            ys = torch.cat([(d @ cam_up - SCENE_MARGIN) / zc, (d @ cam_up + SCENE_MARGIN) / zc]) / ty
            cx, cy = float(xs.max() + xs.min()) / 2, float(ys.max() + ys.min()) / 2
            extent = max(float(xs.max() - xs.min()) / 2, float(ys.max() - ys.min()) / 2)
            target = target + right * cx * tx * dist + cam_up * cy * ty * dist
            dist = dist * extent / SCENE_FILL
        eye = target + dist * view
        # occlusion (PhysX scene query, robot ignored): from the robot's head towards the camera
        sys.path.insert(0, os.path.join(REPO, "tools"))
        from follow_camera import FollowCamera

        probe = FollowCamera(env, prim_path="/World/PreviewProbe")
        head = bp[int(bp[:, 2].argmax())]
        free = probe._free_fraction(tuple(float(v) for v in head), tuple(float(v) for v in eye), margin=0.05)
        note = ""
        if free < 0.999:
            eye = head + (eye - head) * max(free, 0.15)
            note = " (pulled in front of an obstacle)"
        env.scene["preview_camera"].set_world_poses_from_view(eye.unsqueeze(0), target.unsqueeze(0))
        for _ in range(3):
            env.step(prov.get_action(env) if prov is not None else zero)
        print(f"CHECK info preview camera {float((eye - target).norm()):.2f} m from the robot + work area, behind its "
              f"left shoulder{note}", flush=True)
    if preview != "none":
        im = T(env.scene["preview_camera"].data.output["rgb"])[0].cpu().numpy()
        out = a.out or os.path.join(REPO, "img", "tasks", f"{a.task_name}.jpg")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        cv2.imwrite(out, cv2.cvtColor(im, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 85])
        print(f"CHECK info preview: {os.path.relpath(out, REPO)}", flush=True)
    if metrics:
        import json as _json

        print("CHECK_JSON " + _json.dumps(metrics), flush=True)
    print(f"CHECK {'PASSED' if ok else 'PROBLEMS FOUND'}", flush=True)
    os._exit(0 if ok else 1)
