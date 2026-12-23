# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
Unified robot asset loading: a robot can be described by a USD file or a URDF file.

``robot_spawn_cfg(path, ...)`` returns the matching Isaac Lab spawner config, so robot configs
(``robots/unitree.py``) and everything above them do not care which format the asset is in:

* ``.usd / .usda / .usdc`` -> :class:`isaaclab.sim.UsdFileCfg`
* ``.urdf``                -> :class:`isaaclab.sim.UrdfFileCfg`
  The URDF is first normalized (mesh paths resolved to absolute files, see below) into
  ``assets/robots/.urdf_cache/<name>/`` and converted to USD there on first use. Isaac Lab's
  converter caches by content hash, so later runs reuse the generated USD and a modified
  URDF / mesh / config is re-converted automatically.

Inline URDF materials that share a name but not a color get unique names (see _unique_material_names).

Mesh path normalization handles ``package://<pkg>/...``, relative paths and meshes that are
not where the URDF says (e.g. ``meshes/x.STL`` while the file is in ``meshes/meshes/x.STL``):
a mesh is looked up by its path first and by its file name anywhere below the URDF folder second.

End-effector colliders: every robot spawned through these configs (``install_collider_fix``; ``robot_spawn_cfg``
does it, robots/unitree.py does it for its USD robots, sim_main.py for any other robot of a task) gets the
unfaithful convex-hull colliders of its hands / grippers replaced by convex pieces right after it is spawned
(robots/collider_fix.py: a hull fills the gap between gripper fingers, so objects cannot be grasped).
"""

from __future__ import annotations

import functools
import hashlib
import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import isaaclab.sim as sim_utils

PROJECT_ROOT = os.environ.get("PROJECT_ROOT") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF_CACHE_DIR = os.path.join(PROJECT_ROOT, "assets", "robots", ".urdf_cache")

USD_SUFFIXES = (".usd", ".usda", ".usdc")


def _resolve_mesh(filename: str, urdf_dir: str, by_name: dict[str, str]) -> str:
    path = filename
    if path.startswith("package://"):
        path = path[len("package://"):].split("/", 1)[-1]  # drop the package name
    elif path.startswith("file://"):
        path = path[len("file://"):]
    candidates = [path] if os.path.isabs(path) else [os.path.join(urdf_dir, path)]
    for c in candidates:
        if os.path.isfile(c):
            return os.path.abspath(c)
    hit = by_name.get(os.path.basename(path).lower())
    if hit is None:
        raise FileNotFoundError(f"URDF mesh '{filename}' not found below {urdf_dir}")
    return hit


def _unique_material_names(root) -> None:
    """Give every inline material color its own name.

    URDF materials are global by name: exported URDFs often reuse one name (or "") for different
    inline colors - e.g. "silvery" for the light-grey arms and the black Dex1 gripper - and the importer
    then uses the first definition for all of them. Inline materials are renamed after their color, so
    equal colors still share one material. Top-level (named, shared) materials keep their name so that
    ``<material name="..."/>`` references to them still resolve.
    """
    for mat in (m for visual in root.iter("visual") for m in visual.findall("material")):
        color = mat.find("color")
        if color is None or not color.get("rgba"):
            continue  # reference to a named (top-level) material, or a texture
        rgba = [float(v) for v in color.get("rgba").split()]
        base = (mat.get("name") or "material").replace(" ", "_")
        mat.set("name", f"{base}_" + "_".join(f"{int(round(v * 1000)):04d}" for v in rgba))


def _override_link_colors(root, link_colors: dict[str, tuple] | None) -> None:
    """Set the visual color of links whose name fully matches a regex key of ``link_colors`` (rgba)."""
    if not link_colors:
        return
    import re

    rules = [(re.compile(k), v) for k, v in link_colors.items()]
    for link in root.findall("link"):
        rgba = next((v for rx, v in rules if rx.fullmatch(link.get("name", ""))), None)
        if rgba is None:
            continue
        for visual in link.findall("visual"):
            mat = visual.find("material")
            if mat is None:
                mat = ET.SubElement(visual, "material", {"name": ""})
            for child in list(mat):
                mat.remove(child)
            ET.SubElement(mat, "color", {"rgba": " ".join(f"{float(c):g}" for c in rgba)})


def _couple_dex1_urdf_jaws(root) -> None:
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    coupled = 0
    for side in ("left", "right"):
        leader = f"{side}_dex1_finger_joint_1"
        follower = f"{side}_dex1_finger_joint_2"
        if leader not in joints and follower not in joints:
            continue
        if any(name not in joints or joints[name].get("type") != "prismatic" for name in (leader, follower)):
            raise ValueError(f"Expected two prismatic Dex1 jaw joints for {side}")
        mimic = joints[follower].find("mimic")
        if mimic is None:
            mimic = ET.SubElement(joints[follower], "mimic")
        mimic.attrib.update(joint=leader, multiplier="1", offset="0")
        coupled += 1
    if not coupled:
        raise ValueError("No Dex1 jaw pairs found in URDF")


def dex1_actuator(stiffness=800.0, damping=10.0, effort=20.0, *, legacy_usd=False):
    """The single drive supplies the combined effort of the two mechanically coupled jaws."""
    from isaaclab.actuators import ImplicitActuatorCfg

    leader, follower = (".*_hand_Joint1_1", ".*_hand_Joint2_1") if legacy_usd else (
        ".*_dex1_finger_joint_1", ".*_dex1_finger_joint_2"
    )
    return ImplicitActuatorCfg(
        joint_names_expr=[leader, follower],
        stiffness={leader: 2 * stiffness, follower: 0.0},
        damping={leader: 2 * damping, follower: 0.0},
        joint_effort_limit={leader: 2 * effort, follower: 0.0},
        armature=None if legacy_usd else 0.05,
    )


def normalize_urdf(
    urdf_path: str, cache_dir: str | None = None, link_colors: dict[str, tuple] | None = None,
    *, couple_dex1_jaws: bool = False,
) -> str:
    """Write a copy of ``urdf_path`` with absolute, existing mesh paths (and optional link color
    overrides, ``{link-name regex: (r, g, b, a)}``) and return its path."""
    urdf_path = os.path.abspath(urdf_path)
    urdf_dir = os.path.dirname(urdf_path)
    name = os.path.splitext(os.path.basename(urdf_path))[0]
    cache_dir = cache_dir or os.path.join(URDF_CACHE_DIR, name)

    by_name: dict[str, str] = {}
    for root, _, files in os.walk(urdf_dir):
        for f in files:
            by_name.setdefault(f.lower(), os.path.join(root, f))

    tree = ET.parse(urdf_path)
    if couple_dex1_jaws:
        _couple_dex1_urdf_jaws(tree.getroot())
    for mesh in tree.getroot().iter("mesh"):
        mesh.set("filename", _resolve_mesh(mesh.get("filename", ""), urdf_dir, by_name))
    _override_link_colors(tree.getroot(), link_colors)
    _unique_material_names(tree.getroot())
    content = ET.tostring(tree.getroot(), encoding="unicode")

    os.makedirs(cache_dir, exist_ok=True)
    out = os.path.join(cache_dir, f"{name}.urdf")
    old = open(out, encoding="utf-8").read() if os.path.isfile(out) else None
    if old != content:  # keep mtime stable when nothing changed
        with open(out, "w", encoding="utf-8") as f:
            f.write(content)
    return out


# ------------------------------------------------------------------ end-effector colliders (robots/collider_fix.py)
_COLLIDER_FIX_OPTIONS: dict[str, dict] = {}  # asset file -> {"enabled", "links", ...} (defaults when absent)
_DEX1_USD_ASSETS: set[str] = set()


def _asset_file(cfg) -> str:
    return os.path.abspath(getattr(cfg, "usd_path", None) or getattr(cfg, "asset_path", None) or "")


def _is_robot_file_cfg(cfg) -> bool:
    """A plain USD / URDF file spawner config (their subclasses keep their own spawn function)."""
    return type(cfg) in (sim_utils.UrdfFileCfg, sim_utils.UsdFileCfg)


def _plain_spawn_func(cfg):
    """Isaac Lab's own spawn function of a file spawner config. Imported only when a robot is spawned: the module
    imports pxr, which must not be loaded before the simulation app started (robot configs are built before)."""
    from isaaclab.sim.spawners.from_files import from_files

    return from_files.spawn_from_urdf if type(cfg) is sim_utils.UrdfFileCfg else from_files.spawn_from_usd


def _matching_prims(stage, expr: str) -> list:
    """Prims whose path matches ``expr`` (a prim path whose segments may be regular expressions)."""
    import re

    prim = stage.GetPrimAtPath(expr) if re.fullmatch(r"[A-Za-z0-9_/]+", expr) else None
    if prim:
        return [prim]
    level = [stage.GetPseudoRoot()]
    for seg in [x for x in expr.split("/") if x]:
        rx = re.compile(seg)
        level = [c for p in level for c in p.GetChildren() if rx.fullmatch(c.GetName())]
    return level


def _couple_dex1_usd_jaws(prim):
    """Author the same 1:1 constraint as the Dex1 URDFs on legacy G1 USD assets."""
    import newton_usd_schemas  # noqa: F401 (register the USD schema)
    from pxr import Usd, UsdPhysics

    joints = {joint.GetName(): joint for joint in Usd.PrimRange(prim) if joint.IsA(UsdPhysics.PrismaticJoint)}
    for side in ("left", "right"):
        leader = joints[f"{side}_hand_Joint1_1"]
        follower = joints[f"{side}_hand_Joint2_1"]
        if not follower.ApplyAPI("NewtonMimicAPI"):
            raise RuntimeError(f"Could not couple Dex1 joint {follower.GetPath()}")
        follower.CreateRelationship("newton:mimicJoint").SetTargets([leader.GetPath()])


def spawn_robot_asset(prim_path, cfg, translation=None, orientation=None, **kwargs):
    """Spawn function of the robot configs: Isaac Lab's USD / URDF spawner, then the end-effector collider fix on
    every spawned copy (before the physics starts). A failure of the fix never stops the start (the hulls stay)."""
    if not _is_robot_file_cfg(cfg):
        raise TypeError(f"spawn_robot_asset: unsupported spawner config {type(cfg).__name__}")
    plain = _plain_spawn_func(cfg)
    mine, cfg.func = cfg.func, plain  # the URDF converter hashes the config: it must see Isaac Lab's own function
    try:
        prim = plain(prim_path, cfg, translation, orientation, **kwargs)
    finally:
        cfg.func = mine
    if _asset_file(cfg) in _DEX1_USD_ASSETS:
        for copy in _matching_prims(prim.GetStage(), str(prim_path)) or [prim]:
            _couple_dex1_usd_jaws(copy)
    opts = dict(_COLLIDER_FIX_OPTIONS.get(_asset_file(cfg), {}))
    try:
        from robots import collider_fix

        if opts.pop("enabled", True) and collider_fix.enabled():
            for p in _matching_prims(prim.GetStage(), str(prim_path)) or [prim]:
                report = collider_fix.fix_end_effector_colliders(p, **opts)
                print(f"[collider_fix] {p.GetPath()}: {collider_fix.summary(report)}", flush=True)
    except Exception as e:  # noqa: BLE001
        print(f"[collider_fix] skipped ({type(e).__name__}: {e}): the robot keeps its convex-hull colliders", flush=True)
    return prim


def install_collider_fix(spawn_cfg, enabled: bool = True, links: str | None = None, **options):
    """Make a robot's spawner config (UsdFileCfg / UrdfFileCfg) apply the end-effector collider fix after spawning.
    ``links``: regex on link names instead of the automatic end-effector detection; ``options``: thresholds of
    robots/collider_fix.py DEFAULTS. Returns the config (configs of other kinds are returned unchanged)."""
    if spawn_cfg is None or not _is_robot_file_cfg(spawn_cfg):
        return spawn_cfg
    if enabled is not True or links or options:
        _COLLIDER_FIX_OPTIONS[_asset_file(spawn_cfg)] = {"enabled": bool(enabled), "links": links, **options}
    spawn_cfg.func = spawn_robot_asset
    return spawn_cfg


def robot_spawn_cfg(
    asset_path: str,
    *,
    rigid_props: sim_utils.RigidBodyPropertiesCfg | None = None,
    articulation_props: sim_utils.ArticulationRootPropertiesCfg | None = None,
    activate_contact_sensors: bool = True,
    fix_base: bool = True,
    merge_fixed_joints: bool = False,
    force_usd_conversion: bool = False,
    link_colors: dict[str, tuple] | None = None,
    convert_mimic_joints: bool = False,
    couple_dex1_jaws: bool = False,
    collider_fix: bool = True,
    collider_fix_links: str | None = None,
):
    """Spawner config for a robot given as USD or URDF (see module docstring).

    Args:
        asset_path: ``.usd/.usda/.usdc`` or ``.urdf`` file.
        fix_base: URDF only - add a fixed joint between the world and the root link.
            (For USD this is a property of the asset itself.)
        merge_fixed_joints: URDF only - keep False so that sensor / camera links
            (head_link, *_wrist_yaw_link, ...) remain separate prims cameras can attach to.
        force_usd_conversion: URDF only - re-convert even if the cache is up to date.
        link_colors: URDF only - ``{link-name regex: (r, g, b, a)}`` visual color overrides (sRGB).
        convert_mimic_joints: URDF only - import ``<mimic>`` joints as normal joints (the coupling is then applied
            by the controller, e.g. the LinkerHand finger joints of robots/unitree_r17a.py).
        couple_dex1_jaws: constrain the two Dex1 jaws to equal travel in the physics solver.
        collider_fix: replace the unfaithful convex-hull colliders of the end effectors by convex pieces after
            spawning (robots/collider_fix.py; USD and URDF assets alike).
        collider_fix_links: regex on link names for that fix (default: the end effectors are detected from the
            kinematic tree - give it for a hand the detection misses, e.g. a gripper with a single moving jaw).
    """
    common = dict(
        activate_contact_sensors=activate_contact_sensors,
        rigid_props=rigid_props,
        articulation_props=articulation_props,
    )
    suffix = os.path.splitext(asset_path)[1].lower()
    fix = lambda cfg: install_collider_fix(cfg, enabled=collider_fix, links=collider_fix_links)  # noqa: E731
    if suffix in USD_SUFFIXES:
        cfg = sim_utils.UsdFileCfg(usd_path=asset_path, **common)
        if couple_dex1_jaws:
            _DEX1_USD_ASSETS.add(_asset_file(cfg))
        return fix(cfg)
    if suffix == ".urdf":
        if not os.path.isfile(asset_path):
            raise FileNotFoundError(f"Robot URDF not found: {asset_path}")
        fixed = normalize_urdf(asset_path, link_colors=link_colors, couple_dex1_jaws=couple_dex1_jaws)
        cache_dir = os.path.dirname(fixed)
        return fix(sim_utils.UrdfFileCfg(
            asset_path=fixed,
            usd_dir=cache_dir,
            usd_file_name=os.path.splitext(os.path.basename(fixed))[0] + ".usd",
            force_usd_conversion=force_usd_conversion,
            fix_base=fix_base,
            merge_fixed_joints=merge_fixed_joints,
            convert_mimic_joints_to_normal_joints=convert_mimic_joints,
            # gains are set per joint group by the actuator configs of the ArticulationCfg
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                drive_type="force",
                target_type="position",
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=100.0, damping=1.0),
            ),
            **common,
        ))
    raise ValueError(f"Unsupported robot asset type '{suffix}' ({asset_path}); expected .usd/.usda/.usdc or .urdf")


def _urdf_link_chain(urdf_path: str, link: str) -> list[str]:
    root = ET.parse(urdf_path).getroot()
    parent_of = {j.find("child").get("link"): j.find("parent").get("link") for j in root.findall("joint")}
    links = {l.get("name") for l in root.findall("link")}
    if link not in links:
        raise KeyError(f"link '{link}' not found in {urdf_path}")
    chain = [link]
    while chain[-1] in parent_of:
        chain.append(parent_of[chain[-1]])
    return chain[::-1]


def robot_link_prim_path(asset_path: str, link: str) -> str:
    """Path of a robot link prim relative to the robot prim (e.g. ``"head_link"``).

    Use it to attach sensors to a link independent of how the asset is laid out:

    * URDF: the Isaac Sim 6 URDF importer nests every link under its parent link below a
      ``Geometry`` scope, e.g. ``Geometry/AGV_link/.../torso_link/head_link``.
    * USD: the prim named ``link`` is searched in the file (flat G1 USDs give just ``link``).
    """
    suffix = os.path.splitext(asset_path)[1].lower()
    if suffix == ".urdf":
        return "/".join(["Geometry", *_urdf_link_chain(asset_path, link)])
    if suffix in USD_SUFFIXES:
        path = _usd_link_paths(asset_path).get(link)
        if path is None:
            raise KeyError(f"link '{link}' not found in {asset_path}")
        return path
    raise ValueError(f"Unsupported robot asset type '{suffix}' ({asset_path})")


_USD_LINK_SCRIPT = """
import json, sys
from pxr import Usd
stage = Usd.Stage.Open(sys.argv[1])
top = stage.GetDefaultPrim()
out = {}
for prim in Usd.PrimRange(top):
    out.setdefault(prim.GetName(), str(prim.GetPath().MakeRelativePath(top.GetPath())))
print(json.dumps(out))
"""


@functools.lru_cache(maxsize=None)
def _usd_link_paths(asset_path: str) -> dict:
    """{prim name: path relative to the default prim} of a USD file (first match in traversal order).

    Camera presets resolve links while ``tasks`` is imported, before Isaac Sim starts (sim_main.py); importing
    ``pxr`` then loads a USD library that clashes with Kit's (Kit fails with undefined pxr symbols). So the
    stage is always read in a separate Python process (whether Kit runs cannot be told from sys.modules:
    importing isaaclab.app already imports omni.kit.app).
    """
    if not os.path.isfile(asset_path):
        raise FileNotFoundError(asset_path)
    res = subprocess.run([sys.executable, "-c", _USD_LINK_SCRIPT, asset_path], capture_output=True, text=True, timeout=300)
    if res.returncode != 0:
        raise RuntimeError(f"reading {asset_path} failed: {res.stderr.strip()[-500:]}")
    return json.loads(res.stdout.strip().splitlines()[-1])


def apply_material_finish(env, env_ids, asset_name: str = "robot", metal=(0.85, 0.28), dark=(0.45, 0.4), black=(0.0, 0.5),
                          materials: str | None = None):
    """Event (mode "startup"): give the robot's URDF-converted materials a metal / plastic finish.

    The URDF importer only authors a diffuse color (metallic 0, roughness 0.5). The robot meshes are
    instanceable and all reference the converted ``materials.usda`` layer, so that layer is edited in
    memory (the file on disk is not changed). The finish (metallic, roughness) is chosen per material
    from its diffuse color (linear): light -> ``metal``, dark grey -> ``dark``, near black -> ``black``.
    ``materials``: regex; only materials whose name matches it are edited (default: all). Converted material
    names end with their sRGB color, e.g. ``white_0820_0830_0840_1000`` for rgba 0.82 0.83 0.84 1.
    """
    import re

    import omni.usd
    from pxr import Sdf

    stage = omni.usd.get_context().get_stage()
    root = env.scene[asset_name].cfg.spawn
    usd_dir = getattr(root, "usd_dir", None)
    if not usd_dir:
        return
    usd_dir = os.path.abspath(usd_dir)
    edited = 0
    for layer in stage.GetUsedLayers():
        path = os.path.abspath(layer.realPath or "")
        if not (path.startswith(usd_dir) and path.endswith("materials.usda")):
            continue
        scope = layer.GetPrimAtPath("/Materials")
        for spec in scope.nameChildren if scope else []:
            if materials is not None and not re.fullmatch(materials, spec.name):
                continue
            diffuse = spec.attributes.get("inputs:diffuseColor")
            if diffuse is None or diffuse.default is None:
                continue
            lum = sum(float(c) for c in diffuse.default) / 3.0
            metallic, roughness = metal if lum >= 0.3 else (black if lum <= 0.005 else dark)
            for name, value in (("inputs:metallic", metallic), ("inputs:roughness", roughness)):
                attr = spec.attributes.get(name) or Sdf.AttributeSpec(spec, name, Sdf.ValueTypeNames.Float)
                attr.default = float(value)
            edited += 1
    print(f"[robot_assets] material finish applied to {edited} materials of '{asset_name}'")
