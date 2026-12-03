"""Per-robot configuration (one YAML file per robot in ``robots/``), shared by training, evaluation and deployment.

The arm reach / avoid policy is trained the same way for every robot; everything robot-specific lives in
``robots/<name>.yaml``:

* kinematics: URDF, observation frame link, the 7 arm joints, the arm's last link (flange), the end-effector base
  link and its TCP offset, gripper joints;
* the torso posture interface: two lift stages (prismatic, the lift height is split equally), waist pitch and waist
  yaw. A robot without one of them gets a *virtual* joint (range 0) generated into its URDF, so all robots share
  one posture interface (G1-D: real joints; R1-D: virtual waist pitch; R1-7a on a pillar: the pillar's height
  stages and a virtual mount pitch / yaw);
* collision model: arm spheres and body boxes (``tools/robot_spec_tool.py fit`` fits them from the URDF meshes);
* task ranges (lift / waist sampling, TCP and obstacle workspaces);
* simulation actuators and the real robot's DDS slots / gains.

The active robot is chosen with the environment variable ``ARM_ROBOT`` (default ``g1d``).
"""
from __future__ import annotations

import copy
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # arm_reach/
ROBOTS_DIR = os.path.join(REPO, "robots")
# generated task URDFs (virtual joints, absolute mesh paths): under the repository's git-ignored assets/
CACHE_DIR = os.path.join(os.path.dirname(REPO), "assets", "arm_reach", ".urdf_cache", "robots")


def active_robot() -> str:
    return os.environ.get("ARM_ROBOT", "g1d")


@dataclass
class RobotSpec:
    name: str
    urdf: str  # the URDF the task / FK uses (generated when urdf_build is set)
    source_urdf: str
    frame_link: str
    flange_link: str
    ee_base_link: str
    tcp_offset: tuple
    arm_joints: tuple
    lift_joints: tuple
    waist_pitch_joint: str
    waist_yaw_joint: str
    gripper_joints: tuple
    gripper_open: float
    shoulder_link: str
    elbow_link: str
    spheres: list
    body_boxes: list
    task: dict = field(default_factory=dict)
    sim: dict = field(default_factory=dict)
    dds: dict = field(default_factory=dict)
    raw: dict = field(default_factory=dict)
    # end effector, per joint of the RIGHT hand (same order as gripper_joints): position at opening 1 / 0. An
    # opening g in 0..1 sets q = closed + g * (open - closed) (mimic joints: list them with their scaled values)
    gripper_q_open: tuple = ()
    gripper_q_closed: tuple = ()
    ee_mirrored: bool = False  # left hand = mirror image of the right one (else: a copy, as the Dex1)
    mirror_joint_sign: tuple = (1.0, -1.0, -1.0, 1.0, -1.0, 1.0, -1.0)  # left arm joint = sign * mirrored right
    left_arm_boxes: tuple = ("l_upper_arm", "l_forearm", "l_wrist", "l_gripper")  # body boxes on the LEFT arm
    effort_limits: tuple = (25.0, 25.0, 25.0, 25.0, 25.0, 5.0, 5.0)  # [N m] arm joints, shoulder pitch .. wrist yaw
    train: dict = field(default_factory=dict)  # recipe of this robot type (scripts/train_robot.py)
    virtual_joint_names: tuple = ()  # posture joints the robot lacks (generated into the task URDF, range ~0)

    @property
    def gripper_joints_all(self) -> tuple:
        """Hand joints of both arms (right, then left)."""
        return tuple(self.gripper_joints) + tuple(j.replace("right_", "left_", 1) for j in self.gripper_joints)

    @property
    def gripper_q_open_all(self) -> tuple:
        return tuple(self.gripper_q_open) * 2


def _resolve(path: str, base: str) -> str:
    path = os.path.expandvars(os.path.expanduser(path))
    return path if os.path.isabs(path) else os.path.normpath(os.path.join(base, path))


def _merge(a: dict, b: dict) -> dict:
    """b over a: dicts merged recursively, everything else replaced."""
    out = dict(a)
    for k, v in b.items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def _load_yaml(path: str) -> dict:
    """A robot yaml; ``include: other.yaml`` (relative to this file) is loaded first and overlaid by this file."""
    with open(path) as f:
        d = yaml.safe_load(f)
    inc = d.pop("include", None)
    if inc:
        d = _merge(_load_yaml(os.path.join(os.path.dirname(os.path.abspath(path)), inc)), d)
    return d


def load_spec(name: str | None = None) -> RobotSpec:
    name = name or active_robot()
    path = name if name.endswith(".yaml") else os.path.join(ROBOTS_DIR, f"{name}.yaml")
    d = _load_yaml(path)
    base = os.path.dirname(os.path.abspath(path))
    env_key = d.get("urdf_env")  # optional environment override of the source URDF (e.g. G1D_URDF_PATH)
    src = os.environ.get(env_key) if env_key and os.environ.get(env_key) else _resolve(d["urdf"], base)
    urdf = build_urdf(d["name"], src, d.get("urdf_build")) if d.get("urdf_build") else src
    b = d["base"]
    g = d["gripper"]
    n_g = len(g["joints"])
    q_open = tuple(float(x) for x in g.get("q_open", [g.get("open", 0.0)] * n_g))
    q_closed = tuple(float(x) for x in g.get("q_closed", [0.0] * n_g))
    if len(q_open) != n_g or len(q_closed) != n_g:
        raise ValueError(f"{path}: gripper q_open / q_closed need one value per gripper joint ({n_g})")
    vj = tuple(v["name"] for v in (d.get("urdf_build") or {}).get("virtual_joints", []))
    return RobotSpec(
        name=d["name"], urdf=urdf, source_urdf=src, frame_link=d["frame_link"], flange_link=d["flange_link"],
        ee_base_link=d["ee_base_link"], tcp_offset=tuple(d["tcp_offset"]), arm_joints=tuple(d["arm_joints"]),
        lift_joints=tuple(b["lift_joints"]), waist_pitch_joint=b["waist_pitch_joint"],
        waist_yaw_joint=b["waist_yaw_joint"], gripper_joints=tuple(d["gripper"]["joints"]),
        gripper_open=float(max(abs(x) for x in q_open) if q_open else 0.0), shoulder_link=d["posture_links"]["shoulder"],
        elbow_link=d["posture_links"]["elbow"], spheres=d.get("spheres", []), body_boxes=d.get("body_boxes", []),
        task=d.get("task", {}), sim=d.get("sim", {}), dds=d.get("dds", {}), raw=d,
        gripper_q_open=q_open, gripper_q_closed=q_closed, ee_mirrored=bool(d.get("ee_mirrored", False)),
        mirror_joint_sign=tuple(float(x) for x in d.get("mirror_joint_sign", (1.0, -1.0, -1.0, 1.0, -1.0, 1.0, -1.0))),
        left_arm_boxes=tuple(d.get("left_arm_boxes", ("l_upper_arm", "l_forearm", "l_wrist", "l_gripper"))),
        effort_limits=tuple(float(x) for x in d.get("effort_limits", (25.0,) * 5 + (5.0,) * 2)),
        train=d.get("train", {}), virtual_joint_names=vj)


# ------------------------------------------------------------------------------------------------ URDF generation
def _fmt(v) -> str:
    return " ".join(f"{float(x):.9g}" for x in v)


def _add_link(root, name: str, mass: float = 0.05, box=None, rgba=None):
    ln = ET.SubElement(root, "link", name=name)
    ine = ET.SubElement(ln, "inertial")
    ET.SubElement(ine, "origin", xyz="0 0 0", rpy="0 0 0")
    ET.SubElement(ine, "mass", value=f"{mass}")
    i = 1e-4 * max(mass, 0.01)
    ET.SubElement(ine, "inertia", ixx=f"{i}", ixy="0", ixz="0", iyy=f"{i}", iyz="0", izz=f"{i}")
    if box is not None:  # visual only (the arm-vs-body check uses the spec's body boxes)
        vis = ET.SubElement(ln, "visual")
        ET.SubElement(vis, "origin", xyz=_fmt(box["center"]), rpy="0 0 0")
        g = ET.SubElement(vis, "geometry")
        ET.SubElement(g, "box", size=_fmt(box["size"]))
        mat = ET.SubElement(vis, "material", name=f"{name}_mat")
        ET.SubElement(mat, "color", rgba=rgba or "0.6 0.6 0.62 1")
    return ln


def _add_joint(root, name, jtype, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0), axis=None, limit=None):
    j = ET.SubElement(root, "joint", name=name, type=jtype)
    ET.SubElement(j, "origin", xyz=_fmt(xyz), rpy=_fmt(rpy))
    ET.SubElement(j, "parent", link=parent)
    ET.SubElement(j, "child", link=child)
    if axis is not None:
        ET.SubElement(j, "axis", xyz=_fmt(axis))
    if limit is not None:
        ET.SubElement(j, "limit", lower=f"{limit[0]}", upper=f"{limit[1]}", effort=f"{limit[2]}",
                      velocity=f"{limit[3]}")
    return j


def _absolutize_meshes(root, src_dir: str) -> None:
    by_name = {}
    for r, _, files in os.walk(src_dir):
        for fn in files:
            by_name.setdefault(fn.lower(), os.path.join(r, fn))
    for mesh in root.iter("mesh"):
        fn = mesh.get("filename", "")
        p = fn.replace("package://", "")
        cand = [os.path.join(src_dir, p), os.path.join(src_dir, "meshes", p)]
        hit = next((c for c in cand if os.path.exists(c)), None) or by_name.get(os.path.basename(p).lower())
        if hit:
            mesh.set("filename", os.path.abspath(hit))


def build_urdf(name: str, source: str, build: dict) -> str:
    """Generate the task URDF: absolute mesh paths plus the virtual / mount joints of ``build``:

    virtual_joints: [{name, parent, before_joint, axis, xyz}]  insert a revolute joint (range +-1e-3) between ``parent``
        and the joint ``before_joint`` (which is re-parented to the new link); without ``before_joint`` the new link is
        a leaf at ``xyz`` in ``parent`` (H2-D: centred observation frame between the shoulders, virtual waist yaw).
    lift_split: {joint, stage2}  turn one prismatic lift joint into two equal stages starting at 0 (H2-D: -0.45..0 ->
        two stages 0..0.225; real joint q = stage1 + stage2 + lower limit).
    pillar: {root, top_link, min_height, stage_range, mount_rpy}  wrap the URDF on a pillar: root link on the floor,
        two prismatic stages (each stage_range), a fixed offset min_height, then a virtual pitch and a virtual yaw
        joint and the frame link ``top_link``, then the robot's root link.
    """
    tree = ET.parse(source)
    root = tree.getroot()
    _absolutize_meshes(root, os.path.dirname(os.path.abspath(source)))
    joints = {j.get("name"): j for j in root.findall("joint")}
    vlim = (-1e-3, 1e-3, 100.0, 1.0)
    for vj in build.get("virtual_joints", []):
        link = vj["name"].replace("_joint", "_link")
        _add_link(root, link)
        _add_joint(root, vj["name"], "revolute", vj["parent"], link, xyz=vj.get("xyz", (0, 0, 0)), axis=vj["axis"],
                   limit=vlim)
        if vj.get("before_joint"):
            joints[vj["before_joint"]].find("parent").set("link", link)
        # reparent: joints moved from ``parent`` onto the new link, their origins shifted by -xyz (unchanged FK; the
        # new link lies on their chains, e.g. the H2-D centred observation frame between the shoulders)
        off = [float(x) for x in vj.get("xyz", (0, 0, 0))]
        for jn in vj.get("reparent", []):
            jj = joints[jn]
            if jj.find("parent").get("link") != vj["parent"]:
                raise ValueError(f"reparent: {jn} is not a child of {vj['parent']}")
            jj.find("parent").set("link", link)
            o = jj.find("origin")
            p = [float(x) for x in o.get("xyz", "0 0 0").split()]
            o.set("xyz", _fmt([p[i] - off[i] for i in range(3)]))
    ls = build.get("lift_split")
    if ls:  # one prismatic lift joint -> two equal stages from 0 (the task splits the lift height equally on 2 joints)
        import numpy as np

        j1 = joints[ls["joint"]]
        lim = j1.find("limit")
        lo, hi = float(lim.get("lower")), float(lim.get("upper"))
        half = (hi - lo) / 2.0
        o = j1.find("origin")
        xyz = np.array([float(x) for x in o.get("xyz", "0 0 0").split()])
        r, p, y = (float(x) for x in o.get("rpy", "0 0 0").split())
        cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
        rot = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])
        axis = np.array([float(x) for x in j1.find("axis").get("xyz").split()])
        axis = axis / np.linalg.norm(axis)
        o.set("xyz", _fmt(xyz + rot @ axis * lo))  # stage height 0 = the joint's lower limit
        lim.set("lower", "0")
        lim.set("upper", f"{half}")
        child = j1.find("child").get("link")
        mid = ls["joint"].replace("_joint", "") + "_stage1_link"
        # a real mass: a 0.05 kg link between two stiff prismatic drives that carry the whole upper body made PhysX
        # unstable (2026-11-23, H2-D: stage 1 drifted 0.58 m while holding)
        _add_link(root, mid, mass=float(ls.get("mid_mass", 5.0)))
        j1.find("child").set("link", mid)
        _add_joint(root, ls["stage2"], "prismatic", mid, child, axis=tuple(axis),
                   limit=(0.0, half, float(lim.get("effort", 1000)), float(lim.get("velocity", 1.0))))
    pil = build.get("pillar")
    if pil:
        links = [l.get("name") for l in root.findall("link")]
        children = {j.find("child").get("link") for j in root.findall("joint")}
        robot_root = [l for l in links if l not in children][0]
        h0, (s_lo, s_hi) = float(pil["min_height"]), pil["stage_range"]
        hmax = h0 + 2 * float(s_hi)
        foot, s1, s2, top = pil["root"], "pillar_stage1_link", "pillar_stage2_link", pil["top_link"]
        _add_link(root, foot, mass=20.0, box={"center": (0, 0, 0.01), "size": (0.3, 0.3, 0.02)})
        _add_link(root, s1, mass=1.0)
        _add_link(root, s2, mass=1.0)
        _add_link(root, "pillar_head_link", mass=0.5)
        _add_link(root, "pillar_pitch_link", mass=0.2)
        # the pillar column hangs below the top: visible length = max height
        _add_link(root, top, mass=0.5, box={"center": (0, 0, -hmax / 2), "size": (0.12, 0.12, hmax)})
        lim = (s_lo, s_hi, 5000.0, 1.0)
        _add_joint(root, "pillar_stage1_joint", "prismatic", foot, s1, axis=(0, 0, 1), limit=lim)
        _add_joint(root, "pillar_stage2_joint", "prismatic", s1, s2, axis=(0, 0, 1), limit=lim)
        _add_joint(root, "pillar_head_joint", "fixed", s2, "pillar_head_link", xyz=(0, 0, h0))
        _add_joint(root, "pillar_pitch_joint", "revolute", "pillar_head_link", "pillar_pitch_link", axis=(0, 1, 0),
                   limit=vlim)
        _add_joint(root, "pillar_yaw_joint", "revolute", "pillar_pitch_link", top, axis=(0, 0, 1), limit=vlim)
        _add_joint(root, "pillar_mount_joint", "fixed", top, robot_root, rpy=pil.get("mount_rpy", (0, 0, 0)))
    os.makedirs(os.path.join(CACHE_DIR, name), exist_ok=True)
    out = os.path.join(CACHE_DIR, name, f"{name}_task.urdf")
    content = ET.tostring(root, encoding="unicode")
    if not os.path.isfile(out) or open(out, encoding="utf-8").read() != content:
        with open(out, "w", encoding="utf-8") as f:
            f.write(content)
    return out


def ee_links(urdf_path: str, flange_link: str) -> set[str]:
    """Links strictly below the flange (end effector)."""
    from .kinematics import UrdfKinematics

    kin = UrdfKinematics(urdf_path)
    return {l for l in kin.links if l != flange_link and flange_link in kin.chain(l)}


def ee_mount(urdf_path: str, flange_link: str, ee_base_link: str):
    """Pose of the end-effector base link in the flange frame: (pos [3], rot [3x3]) as nested float tuples."""
    import torch

    from .kinematics import UrdfKinematics

    kin = UrdfKinematics(urdf_path)
    poses = kin.forward(torch.zeros(1, len(kin.joint_names), dtype=torch.float64), [flange_link, ee_base_link])
    fp, fr = poses[flange_link]
    tp, tr = poses[ee_base_link]
    rel_r = fr[0].T @ tr[0]
    rel_p = fr[0].T @ (tp[0] - fp[0])
    return tuple(float(v) for v in rel_p), tuple(tuple(float(v) for v in row) for row in rel_r)


def clip_range(rng, lim):
    """Intersect a sampling range with the robot's limits (a robot without a joint has limits (0, 0))."""
    if lim is None:
        return tuple(rng)
    lo, hi = max(rng[0], lim[0]), min(rng[1], lim[1])
    return (lo, hi) if lo <= hi else (lim[0], lim[0])


def deep_copy(d):
    return copy.deepcopy(d)


_ = math  # noqa (kept for yaml expressions in future specs)

# the active robot type (env ARM_ROBOT), loaded once
SPEC = load_spec()
