# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Faithful colliders for end effectors - for every robot (URDF-converted or native USD), every task.

Why: robot assets collide with ONE convex hull per link (the URDF importer's default "Convex Hull", the
``convexHull`` approximation of the USD robots). That is fine for the body, but a hull fills every concavity of a
gripper finger: the L-shaped Dex1 finger of the G1-D / R1-A7-D / R1-7A becomes a wedge that leaves 18 mm between the
open fingers at the grasp centre instead of the 81 mm of the real pads, so nothing wider than 2 cm can be grasped
(found 2026-11-26: an apple pushed the commanded-closed fingers to their open stop).

What: after a robot is spawned (robots/robot_assets.py ``spawn_robot_asset``, the spawn function of every robot config)

1. its end effectors are found from the kinematic tree, without names: the deepest links from which at least two
   movable branches leave (two fingers, a thumb and fingers, ...) and whose links all lie within ``reach`` of it - a
   gripper base / palm with everything attached to it. ``links`` (regex on the link names) overrides the detection;
2. every collision mesh of these links whose convex hull is not faithful (the hull's surface is more than ``min_gap``
   and more than ``min_ratio`` of the mesh size away from the real surface) is replaced by a convex decomposition of
   the mesh (CoACD; pieces stay within ~0.5 mm of the real surface). Faithful hulls and primitive shapes are kept.

The decomposition of a mesh is cached by its geometry (assets/robots/.collider_cache), so only the first start of a
robot pays for it (10 - 60 s per mesh). Nothing is written to the robot asset: the pieces are authored on the stage.
Masses / inertias are not touched (links without an authored mass are skipped: their mass would follow the collider).

Switch off: environment variable ``UNITREE_SIM_COLLIDER_FIX=0``, or ``collider_fix=False`` of ``robot_spawn_cfg``.
Offline report of an asset: ``python robots/collider_fix.py <robot.usd> [--links REGEX]``.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import time

import numpy as np

PROJECT_ROOT = os.environ.get("PROJECT_ROOT") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE_DIR = os.path.join(PROJECT_ROOT, "assets", "robots", ".collider_cache")
VERSION = 2  # of the analysis / decomposition (part of the cache key)
SCOPE = "ee_colliders"  # child prim of a link that holds its convex pieces

DEFAULTS = {
    "min_gap": 0.008,  # [m] hull surface farther than this from the real surface ...
    "min_ratio": 0.08,  # ... and than this fraction of the mesh's bounding-box diagonal: not faithful
    "reach": 0.30,  # [m] an end effector's links lie within this distance of its root link
    "threshold": 0.08,  # CoACD concavity threshold (smaller: more, tighter pieces)
    "max_hulls": 12,  # pieces per collision mesh at most
    "hull_vertices": 60,  # per piece (PhysX GPU convex hulls: 64)
}


def enabled() -> bool:
    return os.environ.get("UNITREE_SIM_COLLIDER_FIX", "1").strip().lower() not in ("0", "false", "off", "no")


# ------------------------------------------------------------------------------------------------ geometry
def hull_gap(vertices: np.ndarray, faces: np.ndarray, samples: int = 3000) -> tuple[float, float]:
    """(gap [m], bounding-box diagonal [m]): how far the convex hull's surface is from the mesh's surface (99th
    percentile over points sampled on the hull). 0 for a convex mesh; the depth of the deepest filled concavity."""
    import trimesh

    mesh = trimesh.Trimesh(np.asarray(vertices, float), np.asarray(faces), process=True)
    diag = float(np.linalg.norm(mesh.bounds[1] - mesh.bounds[0]))
    try:
        hull = mesh.convex_hull
    except Exception:  # degenerate (flat) mesh
        return 0.0, diag
    pts, _ = trimesh.sample.sample_surface(hull, samples, seed=0)
    dist = trimesh.proximity.ProximityQuery(mesh).on_surface(pts)[1]
    return float(np.percentile(dist, 99.0)), diag


def _limit_vertices(hull, limit: int):
    """A convex hull of at most ``limit`` vertices that still contains the given hull's shape closely: the vertices
    farthest from each other are kept (farthest point sampling), then the hull of those."""
    import trimesh

    v = np.asarray(hull.vertices)
    if len(v) <= limit:
        return hull
    keep = [int(np.argmax(np.linalg.norm(v - v.mean(0), axis=1)))]
    d = np.linalg.norm(v - v[keep[0]], axis=1)
    while len(keep) < limit:
        k = int(np.argmax(d))
        keep.append(k)
        d = np.minimum(d, np.linalg.norm(v - v[k], axis=1))
    return trimesh.Trimesh(v[keep], process=False).convex_hull


def decompose(vertices: np.ndarray, faces: np.ndarray, threshold: float, max_hulls: int, hull_vertices: int) -> list:
    """Convex pieces [(vertices [n,3], faces [m,3])] of a mesh (CoACD). Raises if the pieces lose part of the mesh."""
    import coacd
    import trimesh

    coacd.set_log_level("error")
    parts = coacd.run_coacd(coacd.Mesh(np.asarray(vertices, float), np.asarray(faces, np.int32)), threshold=float(threshold),
                            max_convex_hull=int(max_hulls), preprocess_mode="auto", seed=0)
    hulls = []
    for v, f in parts:
        try:
            h = _limit_vertices(trimesh.Trimesh(np.asarray(v, float), np.asarray(f), process=True).convex_hull, hull_vertices)
        except Exception:
            continue  # a degenerate sliver
        if h.volume > 1e-10:
            hulls.append(h)
    if not hulls:
        raise RuntimeError("the decomposition returned no piece")
    # every point of the real surface must be inside (or within 1.5 mm of) a piece: nothing of the link may be lost
    mesh = trimesh.Trimesh(np.asarray(vertices, float), np.asarray(faces), process=True)
    pts, _ = trimesh.sample.sample_surface(mesh, 2000, seed=1)
    outside = np.full(len(pts), np.inf)
    for h in hulls:
        outside = np.minimum(outside, -trimesh.proximity.signed_distance(h, pts))
    lost = float(np.percentile(outside, 99.5))
    if lost > 0.0015:
        raise RuntimeError(f"the pieces miss the surface by {lost * 1000:.1f} mm")
    return [(np.asarray(h.vertices, np.float32), np.asarray(h.faces, np.int32)) for h in hulls]


def analyze(vertices: np.ndarray, faces: np.ndarray, opts: dict, cache_dir: str | None = None, log=print,
            key_data: bytes | None = None) -> dict:
    """{"gap", "diag", "fix": bool, "pieces": [(v, f)] | None, "error": str | None} of a collision mesh, cached.
    ``key_data``: what identifies the geometry in the cache (default: the vertices rounded to 1 um)."""
    cache_dir = cache_dir or CACHE_DIR
    v = np.asarray(vertices, np.float64)
    f = np.asarray(faces, np.int64)
    key = hashlib.sha1()
    key.update(key_data if key_data is not None else np.round(v, 6).tobytes())
    key.update(f.tobytes())
    key.update(json.dumps({k: opts[k] for k in sorted(DEFAULTS)} | {"version": VERSION}).encode())
    path = os.path.join(cache_dir, key.hexdigest()[:24] + ".npz")
    if os.path.isfile(path):
        try:
            with np.load(path, allow_pickle=False) as d:
                meta = json.loads(str(d["meta"]))
                pieces = [(d[f"v{i}"], d[f"f{i}"]) for i in range(meta["pieces"])] if meta["fix"] and not meta.get("error") else None
            return {**meta, "pieces": pieces, "cached": True}
        except Exception:
            pass  # unreadable cache entry: recompute
    gap, diag = hull_gap(v, f)
    out = {"gap": gap, "diag": diag, "fix": bool(gap >= opts["min_gap"] and gap >= opts["min_ratio"] * diag), "error": None}
    pieces = None
    if out["fix"]:
        t0 = time.time()
        try:
            pieces = decompose(v, f, opts["threshold"], opts["max_hulls"], opts["hull_vertices"])
        except Exception as e:  # noqa: BLE001 - never stop a simulation start: the hull stays
            out["error"] = f"{type(e).__name__}: {e}"
        log(f"[collider_fix] decomposed a mesh ({len(f)} faces, hull gap {gap * 1000:.0f} mm) into "
            f"{len(pieces or [])} convex pieces in {time.time() - t0:.0f} s" + (f" - FAILED: {out['error']}" if out["error"] else ""))
    meta = {**out, "pieces": len(pieces or [])}
    try:
        os.makedirs(cache_dir, exist_ok=True)
        tmp = path + f".{os.getpid()}.tmp.npz"
        np.savez_compressed(tmp, meta=json.dumps(meta), **{f"v{i}": p[0] for i, p in enumerate(pieces or [])},
                            **{f"f{i}": p[1] for i, p in enumerate(pieces or [])})
        os.replace(tmp, path)
    except OSError:
        pass  # read-only asset folder: recomputed next time
    return {**out, "pieces": pieces, "cached": False}


# ------------------------------------------------------------------------------------------------ USD
def _bodies_and_joints(robot_prim):
    from pxr import Usd, UsdPhysics

    bodies, joints = {}, []
    for p in Usd.PrimRange(robot_prim):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies[p.GetPath()] = p
        if p.IsA(UsdPhysics.Joint):
            joints.append(p)
    parent, children = {}, {}
    for jp in joints:
        j = UsdPhysics.Joint(jp)
        if j.GetJointEnabledAttr().Get() is False or j.GetExcludeFromArticulationAttr().Get():
            continue  # disabled joints / loop closures are not part of the tree
        b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
        if len(b0) != 1 or len(b1) != 1 or b0[0] not in bodies or b1[0] not in bodies or b1[0] in parent:
            continue  # the joint to the world, or a second parent
        movable = not jp.IsA(UsdPhysics.FixedJoint)
        parent[b1[0]] = (b0[0], movable)
        children.setdefault(b0[0], []).append((b1[0], movable))
    return bodies, parent, children


def find_end_effectors(robot_prim, reach: float = DEFAULTS["reach"]) -> dict:
    """{root link path: [link paths of the end effector, root first]} from the kinematic tree (see module docstring)."""
    from pxr import UsdGeom

    bodies, _, children = _bodies_and_joints(robot_prim)

    def subtree(b):
        out = [b]
        for c, _ in children.get(b, []):
            out += subtree(c)
        return out

    has_motion: dict = {}

    def branch_moves(b) -> bool:  # a movable joint below this link
        if b not in has_motion:
            has_motion[b] = any(m or branch_moves(c) for c, m in children.get(b, []))
        return has_motion[b]

    def qualifies(b) -> bool:
        return sum(1 for c, m in children.get(b, []) if m or branch_moves(c)) >= 2

    xc = UsdGeom.XformCache()
    origin = lambda b: np.array(xc.GetLocalToWorldTransform(bodies[b]).ExtractTranslation())  # noqa: E731
    out = {}
    for b in bodies:
        if not qualifies(b):
            continue
        sub = subtree(b)
        if any(qualifies(c) for c in sub[1:]):
            continue  # not the deepest one (a torso above two hands, a pelvis above the legs)
        o = origin(b)
        if max(float(np.linalg.norm(origin(c) - o)) for c in sub) > reach:
            continue  # two arms on a torso without hands, legs, ...: not an end effector
        out[b] = sub
    return out


def _mesh_triangles(mesh_prim) -> tuple[np.ndarray, np.ndarray]:
    """(points [n,3] in the mesh's own frame, triangles [m,3])."""
    from pxr import UsdGeom

    m = UsdGeom.Mesh(mesh_prim)
    pts = np.asarray(m.GetPointsAttr().Get() or [], np.float64).reshape(-1, 3)
    counts = np.asarray(m.GetFaceVertexCountsAttr().Get() or [], np.int64)
    idx = np.asarray(m.GetFaceVertexIndicesAttr().Get() or [], np.int64)
    if not len(pts) or not len(counts):
        return np.zeros((0, 3)), np.zeros((0, 3), np.int64)
    if (counts == 3).all():
        return pts, idx.reshape(-1, 3)
    faces, k = [], 0
    for n in counts:  # fan triangulation
        faces += [(idx[k], idx[k + j], idx[k + j + 1]) for j in range(1, n - 1)]
        k += n
    return pts, np.asarray(faces, np.int64)


def _colliders_of(body, bodies) -> list:
    """Mesh colliders of a link: [(collision prim, [mesh prims])] (not those of the links nested below it)."""
    from pxr import Usd, UsdGeom, UsdPhysics

    out = []
    it = iter(Usd.PrimRange(body, Usd.TraverseInstanceProxies()))
    for p in it:
        if p != body and p.GetPath() in bodies:
            it.PruneChildren()
            continue
        if p.GetName() == SCOPE:
            it.PruneChildren()
            continue
        if not p.HasAPI(UsdPhysics.CollisionAPI):
            continue
        it.PruneChildren()
        if UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is False:
            continue
        meshes = [q for q in Usd.PrimRange(p, Usd.TraverseInstanceProxies()) if q.IsA(UsdGeom.Mesh)]
        if not meshes:
            continue  # a primitive shape (box, sphere, capsule): exact
        approx = None
        for q in [p] + meshes:
            if q.HasAPI(UsdPhysics.MeshCollisionAPI):
                approx = UsdPhysics.MeshCollisionAPI(q).GetApproximationAttr().Get()
                break
        if approx not in (None, "none", "convexHull"):
            continue  # already decomposed / SDF / a bounding shape somebody chose
        out.append((p, meshes))
    return out


def _disable_collider(stage, prim):
    """Take the original collider out of the simulation (the prim may be inside an instance)."""
    from pxr import Usd, UsdGeom, UsdPhysics

    if not prim.IsInstanceProxy():
        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
        return
    root = prim
    while root and not root.IsInstance():
        root = root.GetParent()
    if not root:
        raise RuntimeError(f"no instance root above {prim.GetPath()}")
    path = prim.GetPath()

    def is_collision(q) -> bool:
        while q and q != root.GetParent():
            if q.HasAPI(UsdPhysics.CollisionAPI):
                return True
            q = q.GetParent()
        return False

    meshes = [q for q in Usd.PrimRange(root, Usd.TraverseInstanceProxies()) if q.IsA(UsdGeom.Mesh)]
    if meshes and all(is_collision(q) for q in meshes):
        root.SetActive(False)  # an instance holding only collision geometry (the URDF importer's layout)
        return
    root.SetInstanceable(False)  # visual and collision geometry share the instance: edit this copy
    UsdPhysics.CollisionAPI(stage.GetPrimAtPath(path)).CreateCollisionEnabledAttr(False)


def _dex1_pad(body_name, pieces):
    """Separate the flat working face from the backing hull on the 41 mm travel Dex1."""
    if not re.fullmatch(r"(left|right)_dex1_finger_link_[12]", body_name):
        return None
    sign = 1 if body_name.endswith("_1") else -1
    for vertices, _ in pieces:
        local = vertices * [1, sign, sign]
        if (np.allclose(local.min(0), [0.0247, -0.0323, -0.0257], atol=[0.001, 0.0025, 0.001])
                and np.allclose(local.max(0), [0.0802, -0.0235, 0.0043], atol=0.001)):
            vertices[:, 1] = sign * np.minimum(local[:, 1], -0.028)
            return (0.05265, -sign * 0.026458, -sign * 0.010658), (0.0495, 0.003084, 0.0268)
    return None


def _author_pieces(stage, body, name: str, pieces: list, source_prim):
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt

    scope_path = body.GetPath().AppendChild(SCOPE)
    if not stage.GetPrimAtPath(scope_path):
        UsdGeom.Xform.Define(stage, scope_path)
    material, _ = UsdShade.MaterialBindingAPI(source_prim).ComputeBoundMaterial("physics")
    extra = [(a.GetName(), a.GetTypeName(), a.Get()) for a in source_prim.GetAttributes()
             if a.GetName().startswith("physxCollision:") and a.HasAuthoredValue()]
    def collision(shape):
        shape.CreatePurposeAttr(UsdGeom.Tokens.guide)
        prim = shape.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim)
        if material:
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, UsdShade.Tokens.weakerThanDescendants, "physics")
        if extra:
            prim.AddAppliedSchema("PhysxCollisionAPI")
            for aname, atype, value in extra:
                prim.CreateAttribute(aname, atype if isinstance(atype, Sdf.ValueTypeName) else Sdf.ValueTypeNames.Float).Set(value)

    pad = _dex1_pad(body.GetName(), pieces)
    if pad:
        cube = UsdGeom.Cube.Define(stage, scope_path.AppendChild("dex1_pad"))
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(*pad[0]))
        cube.AddScaleOp().Set(Gf.Vec3f(*pad[1]))
        collision(cube)
    for i, (v, f) in enumerate(pieces):
        mesh = UsdGeom.Mesh.Define(stage, scope_path.AppendChild(f"{name}_{i:02d}"))
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(v, np.float32)))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.asarray(f, np.int32).reshape(-1)))
        mesh.CreateSubdivisionSchemeAttr("none")
        collision(mesh)
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")


def fix_end_effector_colliders(robot_prim, links: str | None = None, cache_dir: str | None = None, log=print, **options) -> dict:
    """Replace the unfaithful convex-hull colliders of the robot's end-effector links (see module docstring).

    Returns a report {"end_effectors": [root link names], "links": n, "checked": n, "fixed": [{"link", "collider",
    "gap_mm", "pieces"}], "skipped": [...], "seconds": t}. Calling it again on a fixed robot changes nothing."""
    from pxr import UsdGeom, UsdPhysics

    opts = {**DEFAULTS, **{k: v for k, v in options.items() if v is not None}}
    t0 = time.time()
    stage = robot_prim.GetStage()
    bodies, _, _ = _bodies_and_joints(robot_prim)
    if links:
        rx = re.compile(links)
        ee_links = [p for p in bodies if rx.fullmatch(p.name)]
        roots = sorted({p.name for p in ee_links})
    else:
        found = find_end_effectors(robot_prim, opts["reach"])
        ee_links = [p for sub in found.values() for p in sub]
        roots = sorted(p.name for p in found)
    report = {"end_effectors": roots, "links": len(ee_links), "checked": 0, "fixed": [], "skipped": []}
    todo = []
    xc = UsdGeom.XformCache()
    for path in ee_links:
        body = bodies[path]
        if stage.GetPrimAtPath(path.AppendChild(SCOPE)):
            continue  # done before (the function is idempotent)
        colliders = _colliders_of(body, bodies)
        if not colliders:
            continue
        mass = UsdPhysics.MassAPI(body).GetMassAttr().Get() if body.HasAPI(UsdPhysics.MassAPI) else None
        to_body = xc.GetLocalToWorldTransform(body).GetInverse()
        for prim, meshes in colliders:
            # geometry in the link's frame, without the translation (p_link = p_mesh @ A + t): equal meshes of other
            # links (left / right hand, every finger) then share one cache entry
            vs, fs, n, shift, raw = [], [], 0, None, []
            for q in meshes:
                v, f = _mesh_triangles(q)
                M = np.asarray(xc.GetLocalToWorldTransform(q) * to_body, np.float64)  # row vectors
                # the link-relative transform comes out of world transforms: snap away their numerical noise
                # (1e-9 .. 1e-7, different for every robot pose), or equal meshes would not be equal
                A, t = np.round(M[:3, :3], 6) + 0.0, np.round(M[3, :3], 6) + 0.0
                if shift is None:
                    shift = t.copy()
                raw.append(v.astype(np.float32).tobytes() + np.round(A * 1e4).astype(np.int64).tobytes()
                           + np.round((t - shift) * 1e4).astype(np.int64).tobytes())
                vs.append(v @ A + (t - shift))
                fs.append((f[:, ::-1] if np.linalg.det(A) < 0 else f) + n)  # mirrored: keep the outward winding
                n += len(v)
            v, f = np.concatenate(vs), np.concatenate(fs)
            if len(f) < 4:
                continue
            report["checked"] += 1
            res = analyze(v, f, opts, cache_dir, log, key_data=b"".join(raw))
            if res["pieces"]:
                res = {**res, "pieces": [(pv + shift, pf) for pv, pf in res["pieces"]]}
            row = {"link": path.name, "collider": prim.GetName(), "gap_mm": round(res["gap"] * 1000, 1)}
            if not res["fix"]:
                continue
            if res["error"] or not res["pieces"]:
                report["skipped"].append({**row, "reason": res["error"] or "no pieces"})
            elif not mass:
                report["skipped"].append({**row, "reason": "the link has no authored mass (it would change with the collider)"})
            else:
                todo.append((body, prim, res["pieces"], row))
    # edit the stage after everything was read (deactivating an instance invalidates the prims found under it)
    for k, (body, prim, pieces, row) in enumerate(todo):
        name = re.sub(r"[^A-Za-z0-9_]", "_", prim.GetName()) or "collider"
        name = f"{name}_{k}" if sum(1 for b, p, _, _ in todo if b == body and p.GetName() == prim.GetName()) > 1 else name
        try:
            _author_pieces(stage, body, name, pieces, prim)
            _disable_collider(stage, prim)
            report["fixed"].append({**row, "pieces": len(pieces)})
        except Exception as e:  # noqa: BLE001 - the simulation still starts (with the hull)
            scope = stage.GetPrimAtPath(body.GetPath().AppendChild(SCOPE))
            if scope:
                scope.SetActive(False)
            report["skipped"].append({**row, "reason": f"{type(e).__name__}: {e}"})
    report["seconds"] = round(time.time() - t0, 1)
    return report


def summary(report: dict) -> str:
    fixed = report["fixed"]
    text = (f"end effectors {report['end_effectors'] or 'none found'}: {report['checked']} mesh colliders of "
            f"{report['links']} links checked, {len(fixed)} replaced by convex pieces")
    if fixed:
        by = {}
        for r in fixed:
            by.setdefault((r["collider"], r["gap_mm"], r["pieces"]), []).append(r["link"])
        text += " (" + "; ".join(f"{', '.join(ls)}: hull gap {g:g} mm -> {n} pieces" for (_, g, n), ls in by.items()) + ")"
    for r in report["skipped"]:
        text += f"; NOT fixed {r['link']}/{r['collider']} (hull gap {r['gap_mm']} mm): {r['reason']}"
    return text + f" [{report['seconds']} s]"


def main():
    import argparse

    from pxr import Usd

    ap = argparse.ArgumentParser(description="Report (and apply in memory) the end-effector collider fix of a robot USD")
    ap.add_argument("usd")
    ap.add_argument("--links", default=None, help="regex on link names (default: detect the end effectors)")
    ap.add_argument("--save", default=None, help="write the fixed stage to this file (flattened), for inspection")
    a = ap.parse_args()
    stage = Usd.Stage.Open(a.usd)
    root = stage.GetDefaultPrim() or next(iter(stage.GetPseudoRoot().GetChildren()))
    report = fix_end_effector_colliders(root, links=a.links)
    print(summary(report))
    if a.save:
        stage.Flatten().Export(a.save)
        print("saved", a.save)


if __name__ == "__main__":
    main()
