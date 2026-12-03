# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Arm excitation for the real-robot calibration (G1-D, R1-A7-D, H2-D): motion plan, gravity feed-forward, preview,
self-collision check.

The same plan is sent to the simulator and the real robot (launcher/dds_worker.py ``arm_excite``) and both responses
are recorded, so the joints can be identified on the same input (launcher/arm_fit.py). numpy only (no Pinocchio): the
launcher may run in a plain Python; kinematics, dynamics and collision geometry come from the robot's URDF.

Commanded vector: the 14 arm joints (left 15..21, right 22..28), then the other rt/lowcmd motors of the URDF's movable
joints (waist yaw, head pitch / yaw; held at their measured position unless excited), see joint_options(). The
joint selection of the UI is generated from the URDF: option k = 0..6 is the arm joint pair SIDE_JOINTS[k] (both arms
mirrored), options 7, 8, ... the other joints in lowcmd slot order (on the G1-D / R1-A7-D option 7 is the waist yaw,
as in earlier recordings). Movable joints without an rt/lowcmd motor (the H2-D / G1-D waist pitch: own topic) are
listed but cannot be selected. Plan: from the measured start pose (arms hanging, debug mode) a slow move to
a working pose in front of the body, then for every selected joint in turn (both arms mirrored):
  * staircase 0 -> +R/2 -> +R -> +R/2 -> 0 -> -R/2 -> -R -> -R/2 -> 0, held HOLD_S at every level (every level reached
    from both sides): gravity / mass errors, offsets, static friction and hysteresis;
  * constant-speed sweeps -R .. +R .. -R at V_SWEEPS: viscous and Coulomb friction;
  * a chirp CHIRP (amplitude limited so the speed stays below V_CHIRP): inertia (incl. rotor), damping, delay;
  * fast small steps: delay, response;
and back to the start pose. R = scale x nominal range, limited by the joint limits (LIMIT_MARGIN) and by the
self-collision check (Collider: arm vs body / floor / the other arm with the robot's meshes, at the measured lift
height); the working pose and the moves to / from it must be collision-free.

End effector: the hands are not commanded (they keep their own pose), but they are part of the load. The URDF of the
selected end effector (the one the simulator loads, robots/unitree_*.py) gives the masses (gravity feed-forward,
rigid-body model of the identification) and the meshes (collision check). The arm kinematics (axes, origins, limits)
are the same in every end effector variant.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET

import numpy as np

from launcher import robot_profiles as P

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RATE = 250.0  # [Hz] command rate (like unirobot / the real controllers)
SIDE_JOINTS = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")
JOINT_LABELS = ("肩前后（pitch）", "肩侧向（roll）", "肩旋转（yaw）", "肘", "腕旋转（roll）", "腕俯仰（pitch）", "腕偏转（yaw）",
                "腰部左右转（yaw）")
# labels of the other joints, by the motor name of launcher/robot_profiles.py (or the URDF joint name without _joint)
EXTRA_LABELS = {"waist_yaw": "腰部左右转（yaw）", "waist_pitch": "腰部俯仰（pitch）", "head_pitch": "头部俯仰（pitch）",
                "head_yaw": "头部左右转（yaw）"}
HOLD_TAU_LIMIT = 3.0  # [N·m] gravity feed-forward limit of the "hold" motors (head) when they are commanded
HOLD_RANGE = 0.3  # [rad] nominal range at 100 % of a "hold" motor without its own entry in "hold_range"
# URDF joints that are never excitation options: lift / wheels / hand (by name), fixed / continuous joints
_NOT_OPTION = ("wheel", "heave", "lift", "LZ_", "finger", "dex", "hand", "thumb", "index", "middle", "ring", "little",
               "pinky", "gripper")
ARM_JOINTS = [f"{s}_{j}_joint" for s in ("left", "right") for j in SIDE_JOINTS]
ARM_SLOT0 = 15  # lowcmd / lowstate motor of left_shoulder_pitch (left 15..21, right 22..28)
V_MOVE = 0.35  # [rad/s] peak speed of transfers (start -> working pose -> start)
V_STAIR = 0.3  # [rad/s] peak speed between staircase levels
V_STEP = 1.2  # [rad/s] peak speed of the fast steps
V_CHIRP = 1.5  # [rad/s] peak speed during the chirp
V_SWEEPS = (0.1, 0.3, 0.6)  # [rad/s] constant-speed sweeps (friction curve)
HOLD_S = 1.2  # [s] hold at every staircase level
CHIRP = (0.2, 3.0, 15.0)  # [Hz] from, to, [s] duration
LIMIT_MARGIN = 0.15  # [rad] kept from the URDF joint limits
G = 9.81

# per robot: URDF of the simulator (identical to unirobot's real-robot model for the arms / waist / lift), unirobot's
# arm gains, the waist yaw (lowcmd slot, unirobot gains; None: no waist yaw), other motors held at their measured
# position (head), the lift (joints, joint value at height 0, preview height), the vendor motion service to release
# before low-level control (MotionSwitcher), the working pose (left arm; the right one mirrored), nominal ranges R at
# 100 % per left-arm joint [rad] and gravity feed-forward limits [N·m]
ROBOTS = {
    "g1d": {
        "label": "G1-D",
        "urdf": {"dex1": "assets/urdf/g1_d_description/g1_d_with_dex1_1.urdf",  # per end effector, first: default
                 "dex3": "assets/urdf/g1_d_description/g1_d_dex3_1.urdf"},
        "kp": (80, 80, 80, 80, 40, 40, 40), "kd": (3, 3, 3, 3, 1.5, 1.5, 1.5),
        "tau_limit": (12, 12, 12, 12, 3, 3, 3),
        "waist": {"joint": "torso_Joint", "slot": 12, "kp": 100.0, "kd": 2.0, "tau_limit": 10.0, "range": 0.5},
        "hold": {},
        "lift": {"joints": ("LZ_mt_Joint", "LZ_it_Joint"), "zero": 0.0, "preview": 0.0},
        "motion_service": None,
        "work_pose": (-0.25, 0.3, 0.0, 0.4, 0.0, 0.0, 0.0),
        "range": (0.6, 0.35, 0.6, 0.6, 0.8, 0.5, 0.6),
    },
    "r1a7d": {
        "label": "R1-A7-D",
        "urdf": {"dex1": "assets/urdf/r1_d_description/r1_d_with_dex1_1.urdf",
                 "dex2_5": "assets/urdf/r1_d_description/r1_d_with_dex2_5.urdf"},
        "kp": (50, 50, 40, 40, 30, 30, 30), "kd": (2, 2, 2, 2, 2, 2, 2),
        "tau_limit": (15, 15, 12, 12, 3, 3, 3),
        "waist": {"joint": "waist_yaw_joint", "slot": 13, "kp": 50.0, "kd": 3.0, "tau_limit": 10.0, "range": 0.5},
        "hold": {29: (50.0, 2.0), 30: (10.0, 0.1)},  # head pitch / yaw
        "hold_range": {29: 0.3, 30: 0.5},  # [rad] nominal range at 100 % when a head joint is excited
        "lift": {"joints": ("lift_stage1_joint", "lift_stage2_joint"), "zero": 0.0, "preview": 0.35},
        "motion_service": "ai",
        "work_pose": (-0.25, 0.3, 0.0, 0.4, 0.0, 0.0, 0.0),
        "range": (0.6, 0.35, 0.6, 0.6, 0.8, 0.5, 0.6),
    },
    "h2d": {
        "label": "H2-D",
        "urdf": {"dex1": "assets/urdf/h2d_description/h2d.urdf"},
        "kp": (300, 300, 300, 300, 40, 40, 40), "kd": (3, 3, 3, 3, 1.5, 1.5, 1.5),
        "tau_limit": (22, 22, 22, 22, 3, 3, 3),
        "waist": None,  # waist pitch only (own topic, position profile): not part of the arm excitation
        "hold": {29: (40.0, 1.5), 30: (40.0, 1.5)},  # head pitch / yaw
        "hold_range": {29: 0.3, 30: 0.5},  # [rad] nominal range at 100 % when a head joint is excited
        "lift": {"joints": ("waist_heave_joint",), "zero": -0.45, "preview": 0.15},
        "motion_service": None,
        "work_pose": (-0.25, 0.3, 0.0, 0.4, 0.0, 0.0, 0.0),
        "range": (0.6, 0.35, 0.6, 0.6, 0.8, 0.5, 0.6),
    },
}


def _slot_gains(robot: str) -> dict:
    """lowcmd slot -> (kp, kd, feed-forward limit, nominal range) of the non-arm motors that can be commanded."""
    cfg = ROBOTS[robot]
    out = {}
    w = cfg["waist"]
    if w:
        out[w["slot"]] = (w["kp"], w["kd"], w["tau_limit"], w["range"])
    for slot, (kp, kd) in cfg["hold"].items():
        out[int(slot)] = (kp, kd, HOLD_TAU_LIMIT, (cfg.get("hold_range") or {}).get(slot, HOLD_RANGE))
    return out


def _joint_slots(robot: str, t: "UrdfTree") -> dict:
    """URDF joint name -> lowcmd slot of the non-arm joints: the waist entry's joint, else the motor name of
    launcher/robot_profiles.py + "_joint" (head_pitch -> head_pitch_joint)."""
    out = {}
    w = ROBOTS[robot]["waist"]
    if w and w["joint"] in t.by_name:
        out[w["joint"]] = w["slot"]
    for slot, label in P.get_robot(robot).get("motors", {}).items():
        name = f"{label}_joint"
        if name in t.by_name and name not in out and slot not in out.values():
            out[name] = int(slot)
    return out


def joint_options(robot: str) -> list:
    """The joint selection of the excitation, generated from the URDF's movable joints (see the module doc):
    [{"index": k or None, "label", "joints": [URDF names], "slot", "enabled", "reason"}]."""
    if robot in _OPTIONS:
        return _OPTIONS[robot]
    t = tree(robot)
    movable = [j["name"] for j in t.joints.values() if j["type"] in ("revolute", "prismatic")]
    opts = []
    for k, j in enumerate(SIDE_JOINTS):
        names = [f"{s}_{j}_joint" for s in ("left", "right")]
        if all(n in t.by_name for n in names):
            opts.append({"index": k, "label": JOINT_LABELS[k], "joints": names, "slot": None, "enabled": True, "reason": None})
    slots, gains = _joint_slots(robot, t), _slot_gains(robot)
    extra = []
    for n in movable:
        if n in ARM_JOINTS or any(w.lower() in n.lower() for w in _NOT_OPTION):
            continue
        short = n[:-len("_joint")] if n.endswith("_joint") else n
        slot = slots.get(n)
        label = (EXTRA_LABELS.get(P.motor_label(robot, slot) if slot is not None else short) or EXTRA_LABELS.get(short)
                 or _axis_label(t, n) or short)
        reason = None
        if slot is None:
            reason = "没有对应的 rt/lowcmd 电机（独立话题或未配置），不能激励"
        elif slot not in gains:
            reason = f"电机 {slot} 没有配置增益（launcher/arm_excite.py ROBOTS），不能激励"
        extra.append({"index": None, "label": label, "joints": [n], "slot": slot, "enabled": reason is None, "reason": reason})
    k = 7
    for o in sorted((o for o in extra if o["enabled"]), key=lambda o: o["slot"]):
        o["index"] = k
        k += 1
    opts += sorted(extra, key=lambda o: (not o["enabled"], o["index"] or 0))
    _OPTIONS[robot] = opts
    return opts


_OPTIONS: dict = {}


def _axis_label(t: "UrdfTree", name: str) -> str | None:
    """Label of an unnamed trunk joint from its axis (G1-D: "Yaw_Joint" is the waist PITCH, axis y)."""
    c = t.by_name[name]
    arm = t.by_name.get("left_shoulder_pitch_joint")
    if arm is None or not t._below(arm, c):
        return None
    ax = np.abs(t.joints[c]["axis"])
    return "腰部" + ("侧倾（roll）", "俯仰（pitch）", "左右转（yaw）")[int(np.argmax(ax))] + f"：{name}"


def option_vector(robot: str, k: int) -> list:
    """Indices into the commanded vector moved by option k (both arms: [k, 7 + k])."""
    if k < 7:
        return [k, 7 + k]
    return [motors(robot)["extra"][k]]


def option_label(robot: str, k: int) -> str:
    return next((o["label"] for o in joint_options(robot) if o["index"] == k), f"关节 {k}")


def motors(robot: str) -> dict:
    """The commanded vector: joint names, lowcmd slots, gains, feed-forward limits, nominal ranges (arms, then the
    excitable non-arm joints of joint_options() in slot order). "waist": vector index of the waist yaw (None: none),
    "extra": option index -> vector index."""
    cfg = ROBOTS[robot]
    names, slots = list(ARM_JOINTS), list(range(ARM_SLOT0, ARM_SLOT0 + 14))
    kp, kd, lim = list(cfg["kp"]) * 2, list(cfg["kd"]) * 2, list(cfg["tau_limit"]) * 2
    rng, extra = [], {}
    gains = _slot_gains(robot)
    for o in joint_options(robot):
        if o["index"] is None or o["index"] < 7:
            continue
        g = gains[o["slot"]]
        extra[o["index"]] = len(names)
        names.append(o["joints"][0]); slots.append(o["slot"]); kp.append(g[0]); kd.append(g[1]); lim.append(g[2]); rng.append(g[3])
    w = cfg["waist"]
    waist = names.index(w["joint"]) if w and w["joint"] in names else None
    return {"names": names, "slots": slots, "kp": np.array(kp, float), "kd": np.array(kd, float),
            "tau_limit": np.array(lim, float), "range": list(cfg["range"]) + rng, "waist": waist, "extra": extra}


def hold_slots(robot: str) -> dict:
    """The "hold" motors that are not in the commanded vector: slot -> (kp, kd)."""
    commanded = set(motors(robot)["slots"])
    return {int(s): g for s, g in ROBOTS[robot]["hold"].items() if int(s) not in commanded}


def lift_joints(robot: str, height: float | None) -> dict:
    """Lift joint positions for a lift height [m] (None: the preview height)."""
    lf = ROBOTS[robot]["lift"]
    h = lf["preview"] if height is None else float(height)
    return {n: (h / len(lf["joints"]) if lf["zero"] == 0.0 else h + lf["zero"]) for n in lf["joints"]}


# ------------------------------------------------------------------------------------------------ URDF tree
def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_rot(axis, q):
    a = np.asarray(axis, float)
    a = a / (np.linalg.norm(a) or 1.0)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * k @ k


def _origin(el):
    o = el.find("origin") if el is not None else None
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return np.array(xyz), _rpy(*rpy)


class UrdfTree:
    """Kinematic tree of a URDF: forward kinematics and gravity torques (fixed base at the root link)."""

    def __init__(self, path: str):
        root = ET.parse(path).getroot()
        self.links = {}
        for ln in root.findall("link"):
            inert = ln.find("inertial")
            self.inertia = getattr(self, "inertia", {})
            if inert is not None and inert.find("mass") is not None:
                com, rot = _origin(inert)
                self.links[ln.get("name")] = (float(inert.find("mass").get("value")), com)
                i = inert.find("inertia")
                g = (lambda k: float(i.get(k, 0.0))) if i is not None else (lambda k: 0.0)
                tensor = np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]])
                self.inertia[ln.get("name")] = rot @ tensor @ rot.T  # about the COM, in the link frame
            else:
                self.links[ln.get("name")] = (0.0, np.zeros(3))
                self.inertia[ln.get("name")] = np.zeros((3, 3))
        self.joints = {}  # child link -> joint dict
        for j in root.findall("joint"):
            xyz, rot = _origin(j)
            ax = j.find("axis")
            lim = j.find("limit")
            self.joints[j.find("child").get("link")] = {
                "name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
                "xyz": xyz, "rot": rot, "axis": np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()]),
                "effort": float(lim.get("effort", "0") or 0) if lim is not None else 0.0,
                "lower": float(lim.get("lower", "-3.14")) if lim is not None else -math.pi,
                "upper": float(lim.get("upper", "3.14")) if lim is not None else math.pi}
        children = set(self.joints)
        self.root = next(n for n in self.links if n not in children)
        self.by_name = {j["name"]: c for c, j in self.joints.items()}

    def limits(self, joint: str):
        j = self.joints[self.by_name[joint]]
        return j["lower"], j["upper"]

    def fk(self, q: dict) -> dict:
        """link -> (position, rotation) in the root frame for joint positions ``q`` (missing joints at 0)."""
        out = {self.root: (np.zeros(3), np.eye(3))}

        def pose(link):
            if link in out:
                return out[link]
            j = self.joints[link]
            p, r = pose(j["parent"])
            pj, rj = p + r @ j["xyz"], r @ j["rot"]
            v = q.get(j["name"], 0.0)
            if j["type"] in ("revolute", "continuous"):
                rj = rj @ _axis_rot(j["axis"], v)
            elif j["type"] == "prismatic":
                pj = pj + rj @ (j["axis"] * v)
            out[link] = (pj, rj)
            return out[link]

        for link in self.links:
            pose(link)
        return out

    def gravity_torques(self, q: dict, joints: list, gravity=(0.0, 0.0, -G)) -> np.ndarray:
        """Torques that hold ``joints`` against gravity (revolute joints; the base fixed, gravity in the root frame):
        minus the moment of the weight of everything below each joint about its axis."""
        poses = self.fk(q)
        g = np.asarray(gravity, float)
        names = list(self.links)
        mass = np.array([self.links[n][0] for n in names])
        com = np.array([poses[n][0] + poses[n][1] @ self.links[n][1] for n in names])
        out = []
        for name in joints:
            child = self.by_name[name]
            sub = self._subtree(child, names)
            m = float(mass[sub].sum())
            if m <= 0:
                out.append(0.0)
                continue
            c = (mass[sub, None] * com[sub]).sum(0) / m
            j = self.joints[child]
            p_parent, r_parent = poses[j["parent"]]
            pj = p_parent + r_parent @ j["xyz"]
            axis_w = poses[child][1] @ (j["axis"] / np.linalg.norm(j["axis"]))
            out.append(-float(np.cross(c - pj, m * g) @ axis_w))
        return np.array(out)

    def rnea(self, q: dict, dq: dict, ddq: dict, joints: list, fixed: dict | None = None, gravity=G) -> np.ndarray:
        """Inverse dynamics (recursive Newton-Euler, base fixed and level): the torques of ``joints`` that produce
        accelerations ``ddq`` at ``q``, ``dq`` against gravity. Values are arrays over time (N,) - vectorized over the
        samples; joints not in q / dq / ddq: 0 (``fixed``: constant positions, e.g. the lift)."""
        n = len(next(iter(q.values())))
        fixed = fixed or {}
        order = []  # links root -> leaves
        children = {}
        for c, j in self.joints.items():
            children.setdefault(j["parent"], []).append(c)
        stack = [self.root]
        while stack:
            l = stack.pop()
            order.append(l)
            stack.extend(children.get(l, []))
        R, o, w, al, a = {}, {}, {}, {}, {}
        R[self.root] = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
        o[self.root] = np.zeros((n, 3))
        w[self.root], al[self.root] = np.zeros((n, 3)), np.zeros((n, 3))
        a[self.root] = np.tile([0.0, 0.0, gravity], (n, 1))  # base accelerating upwards = gravity
        axw = {}
        zero = np.zeros(n)
        for l in order[1:]:
            j = self.joints[l]
            p = j["parent"]
            Rp = R[p]
            name = j["name"]
            v = q.get(name, fixed.get(name, 0.0) + zero)
            v = np.asarray(v, float) + zero
            vd = np.asarray(dq.get(name, zero), float) + zero
            vdd = np.asarray(ddq.get(name, zero), float) + zero
            oj = o[p] + Rp @ j["xyz"]
            Rj = Rp @ j["rot"]
            nrm = float(np.linalg.norm(j["axis"]))
            ax = j["axis"] / nrm if nrm > 0 else np.array([1.0, 0.0, 0.0])
            ax_w = Rj @ ax
            if j["type"] in ("revolute", "continuous"):
                c, s_ = np.cos(v), np.sin(v)
                k = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                rot = np.eye(3)[None] + s_[:, None, None] * k[None] + (1 - c)[:, None, None] * (k @ k)[None]
                R[l] = Rj @ rot
                o[l] = oj
                w[l] = w[p] + ax_w * vd[:, None]
                al[l] = al[p] + ax_w * vdd[:, None] + np.cross(w[p], ax_w * vd[:, None])
                r = oj - o[p]
                a[l] = a[p] + np.cross(al[p], r) + np.cross(w[p], np.cross(w[p], r))
            else:  # prismatic / fixed
                R[l] = Rj
                o[l] = oj + (ax_w * v[:, None] if j["type"] == "prismatic" else 0.0)
                w[l], al[l] = w[p].copy(), al[p].copy()
                r = o[l] - o[p]
                a[l] = (a[p] + np.cross(al[p], r) + np.cross(w[p], np.cross(w[p], r))
                        + (2 * np.cross(w[p], ax_w * vd[:, None]) + ax_w * vdd[:, None] if j["type"] == "prismatic" else 0.0))
            axw[l] = ax_w
        f, nn = {}, {}
        for l in reversed(order):
            m, com = self.links.get(l, (0.0, np.zeros(3)))
            rc = R[l] @ com
            ac = a[l] + np.cross(al[l], rc) + np.cross(w[l], np.cross(w[l], rc))
            Iw = R[l] @ self.inertia.get(l, np.zeros((3, 3))) @ np.swapaxes(R[l], 1, 2)
            F = m * ac
            N = np.einsum("nij,nj->ni", Iw, al[l]) + np.cross(w[l], np.einsum("nij,nj->ni", Iw, w[l]))
            fl, nl = F.copy(), N + np.cross(rc, F)
            for c in children.get(l, []):
                fl += f[c]
                nl += nn[c] + np.cross(o[c] - o[l], f[c])
            f[l], nn[l] = fl, nl
        out = []
        for name in joints:
            l = self.by_name[name]
            j = self.joints[l]
            out.append(np.einsum("ni,ni->n", nn[l] if j["type"] != "prismatic" else f[l], axw[l]))
        return np.array(out)

    def _subtree(self, root_link: str, names: list) -> np.ndarray:
        cache = self.__dict__.setdefault("_sub_cache", {})
        if root_link not in cache:
            cache[root_link] = np.array([self._below(n, root_link) for n in names])
        return cache[root_link]

    def _below(self, link: str, ancestor: str) -> bool:
        while link is not None:
            if link == ancestor:
                return True
            link = self.joints[link]["parent"] if link in self.joints else None
        return False


_TREES: dict = {}


def end_effector(robot: str, ee: str | None = None) -> str:
    """The end effector whose URDF is used (None / "": the default, the first one). ValueError if it has none."""
    urdfs = ROBOTS[robot]["urdf"]
    if not ee:
        return next(iter(urdfs))
    if ee not in urdfs:
        raise ValueError(f"{ROBOTS[robot]['label']} 没有末端执行器 {ee} 的机器人模型（可选：{'、'.join(urdfs)}）")
    return ee


def urdf_path(robot: str, ee: str | None = None) -> str:
    return os.path.join(REPO, ROBOTS[robot]["urdf"][end_effector(robot, ee)])


def tree(robot: str, ee: str | None = None) -> UrdfTree:
    """Kinematic / dynamic tree of the robot with an end effector (default: the first; the arm kinematics are the
    same for all, the hand masses are not)."""
    key = (robot, end_effector(robot, ee))
    if key not in _TREES:
        _TREES[key] = UrdfTree(urdf_path(robot, ee))
    return _TREES[key]


def motor_peaks(robot: str, names, ee: str | None = None) -> np.ndarray:
    """Peak torque [N·m] of the joints ``names`` from the robot's URDF (<limit effort>); NaN where it has none."""
    root = ET.parse(urdf_path(robot, ee)).getroot()
    eff = {}
    for j in root.findall("joint"):
        lim = j.find("limit")
        if lim is not None and lim.get("effort") is not None:
            eff[j.get("name")] = float(lim.get("effort"))
    return np.array([eff.get(n, np.nan) for n in names], float)


# ------------------------------------------------------------------------------------------------ plan
DEFAULT_START = (0.0, 0.1, 0.0, 1.3, 0.0, 0.0, 0.0)  # typical hanging arms (preview before a robot is connected)
SAFETY_MARGIN = 0.8  # [m] added to the arms' horizontal reach for the required free radius around the robot


def mirror_signs(robot: str) -> np.ndarray:
    """Right-arm joint sign that mirrors the left arm across the sagittal plane (from the URDF axes)."""
    t = tree(robot)
    poses = t.fk({})
    out = []
    for j in SIDE_JOINTS:
        def axis(side):
            c = t.by_name[f"{side}_{j}_joint"]
            return poses[c][1] @ (t.joints[c]["axis"] / np.linalg.norm(t.joints[c]["axis"]))
        al, ar = axis("left"), axis("right")
        out.append(1.0 if ar @ np.array([-al[0], al[1], -al[2]]) >= 0 else -1.0)
    return np.array(out)


def both(robot: str, left7) -> np.ndarray:
    """14 arm joint values from the left-arm values (the right arm mirrored)."""
    left7 = np.asarray(left7, float)
    return np.concatenate([left7, left7 * mirror_signs(robot)])


def _minjerk(n):
    s = np.linspace(0.0, 1.0, n)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


class Plan:
    """q(t) of the commanded joints sampled at RATE, with labelled segments."""

    def __init__(self, dim: int):
        self.q = [np.zeros((0, dim))]
        self.segments = []
        self.n = 0

    @property
    def last(self):
        for a in reversed(self.q):
            if len(a):
                return a[-1]
        return None

    def add(self, arr, label, kind, joint=None):
        arr = np.asarray(arr, float)
        if not len(arr):
            return
        self.segments.append({"t0": round(self.n / RATE, 3), "t1": round((self.n + len(arr)) / RATE, 3),
                              "label": label, "kind": kind, "joint": joint})
        self.q.append(arr)
        self.n += len(arr)

    def move(self, target, vmax, label, kind="move", joint=None, min_t=0.3):
        a = self.last
        d = np.asarray(target, float) - a
        dur = max(min_t, 1.875 * float(np.abs(d).max()) / vmax)  # min-jerk peak speed = 1.875 * d / T
        n = max(2, int(round(dur * RATE)))
        self.add(a + np.outer(_minjerk(n), d), label, kind, joint)

    def hold(self, seconds, label, kind="hold", joint=None):
        self.add(np.repeat(self.last[None], int(round(seconds * RATE)), axis=0), label, kind, joint)

    def ramp(self, target, v, label, kind, joint=None):
        """Constant speed ``v`` to ``target`` (the largest joint change sets the time)."""
        a = self.last
        d = np.asarray(target, float) - a
        m = max(2, int(round(float(np.abs(d).max()) / v * RATE)))
        self.add(a + np.outer(np.linspace(0.0, 1.0, m), d), label, kind, joint)

    def array(self):
        return np.concatenate(self.q)


def _unit(robot: str, k: int) -> np.ndarray:
    m = motors(robot)
    u = np.zeros(len(m["names"]))
    if k >= 7:
        u[m["extra"][k]] = 1.0
    else:
        u[k], u[7 + k] = 1.0, mirror_signs(robot)[k]
    return u


def _ranges(robot: str, scale: float, work: np.ndarray, joints: list) -> dict:
    """Nominal range R per selected joint: scale x nominal, within the joint limits (both arms, LIMIT_MARGIN)."""
    t, m = tree(robot), motors(robot)
    out = {}
    for k in joints:
        r = scale * m["range"][m["extra"][k] - 7 if k >= 7 else k]
        u = _unit(robot, k)
        for i in np.nonzero(u)[0]:
            lo, hi = t.limits(m["names"][i])
            r = min(r, work[i] - lo - LIMIT_MARGIN, hi - work[i] - LIMIT_MARGIN)
        out[k] = max(0.0, r)
    return out


class CollisionError(ValueError):
    pass


def make_plan(robot: str, q_start=None, scale: float = 0.5, joints=None, t_ramp: float | None = None,
              lift: float | None = None, check: bool = True, ee: str | None = None) -> dict:
    """Excitation plan from ``q_start`` (commanded vector, see motors(); None: typical hanging arms, waist 0).
    ``t_ramp``: duration of the move to the working pose (the same for the simulator and the real robot so that the
    excitation is aligned). ``lift``: lift height [m] (None: the preview height) for the collision check. ``ee``: the
    end effector (its meshes for the collision check).
    Raises CollisionError when the working pose or the move to it would hit the robot / the floor."""
    cfg, m = ROBOTS[robot], motors(robot)
    dim = len(m["names"])
    allowed = list(range(7)) + sorted(m["extra"])
    joints = list(range(7)) if joints is None else [k for k in sorted({int(j) for j in joints}) if k in allowed]
    scale = max(0.1, min(1.0, float(scale)))
    if q_start is None:
        q0 = np.zeros(dim)
        q0[:14] = both(robot, DEFAULT_START)
    else:
        q0 = np.asarray(q_start, float)
    work = q0.copy()
    work[:14] = both(robot, cfg["work_pose"])
    t = tree(robot)
    for k in joints:  # an excited non-arm joint (head / waist) works inside its limits, with room for its range
        if k >= 7:
            i = m["extra"][k]
            lo, hi = t.limits(m["names"][i])
            room = min(scale * m["range"][i - 7], (hi - lo) / 2 - LIMIT_MARGIN)  # range: 7 arm entries, then the extras (vector 14..)
            work[i] = float(np.clip(q0[i], lo + LIMIT_MARGIN + max(room, 0.0), hi - LIMIT_MARGIN - max(room, 0.0)))
    fixed = lift_joints(robot, lift)
    R = _ranges(robot, scale, work, joints)
    notes = []
    key_poses = [q0, work]
    if check:
        col = collider(robot, ee)
        floor = col.floor_z(fixed)
        pose = lambda q: {**fixed, **dict(zip(m["names"], map(float, q)))}  # noqa: E731
        start_hits = set(col.check(pose(q0), floor))  # e.g. the hanging arms resting on the base
        hits = col.check(pose(work), floor)
        if hits:
            raise CollisionError("工作姿态会碰到机体：" + "；".join(f"{a} ↔ {b}" for a, b in hits[:4])
                                 + ("（升降太低？）" if any(b != "midline" for _, b in hits) else ""))
        for s_ in np.linspace(0.0, 1.0, 9)[1:-1]:  # the move to the working pose (and back)
            q = q0 + s_ * (work - q0)
            new = [h for h in col.check(pose(q), floor) if h not in start_hits]
            if new:
                raise CollisionError("从当前姿态移到工作姿态会碰到机体：" + "；".join(f"{a} ↔ {b}" for a, b in new[:4])
                                     + "（R1-A7-D 请先把升降调高）")
        for k in joints:  # shrink a joint's range until its whole sweep is free
            u = _unit(robot, k)
            for _ in range(8):
                if R[k] < 0.03:
                    break
                bad = [h for f in (-1.0, -0.66, -0.33, 0.33, 0.66, 1.0) for h in col.check(pose(work + f * R[k] * u), floor)]
                if not bad:
                    break
                R[k] *= 0.75
                if _ == 0:
                    notes.append(f"{option_label(robot, k)}：为避免碰撞（{bad[0][0]} ↔ {bad[0][1]}）缩小范围")
            if R[k] < 0.03:
                notes.append(f"{option_label(robot, k)}：范围太小（碰撞 / 限位），跳过")
        key_poses += [work + f * R[k] * _unit(robot, k) for k in joints for f in (-1.0, 1.0)]
    p = Plan(dim)
    p.add(q0[None], "起始姿态", "start")
    need = 1.875 * float(np.abs(work - q0).max()) / V_MOVE
    ramp = max(2.0, need if t_ramp is None else max(t_ramp, need))
    n = int(round(ramp * RATE))
    p.add(q0 + np.outer(_minjerk(n), work - q0), "移动到工作姿态", "move")
    p.hold(1.0, "保持工作姿态")
    excite_t0 = p.n / RATE
    for k in joints:
        r = R[k]
        if r < 0.03:
            continue
        name, u = option_label(robot, k), _unit(robot, k)
        for lv in (0.5, 1.0, 0.5, 0.0, -0.5, -1.0, -0.5, 0.0):  # staircase, every level reached from both sides
            p.move(work + lv * r * u, V_STAIR, f"{name}：静止点 {lv * r:+.2f} rad", "stair_move", k, 0.4)
            p.hold(HOLD_S, f"{name}：静止点 {lv * r:+.2f} rad（保持）", "stair", k)
        p.move(work - r * u, V_MOVE, f"{name}：匀速往返", "sweep_move", k)
        for v in V_SWEEPS:  # constant-speed sweeps
            p.ramp(work + r * u, v, f"{name}：匀速 {v:g} rad/s", "sweep", k)
            p.ramp(work - r * u, v, f"{name}：匀速 {v:g} rad/s", "sweep", k)
        p.move(work, V_MOVE, f"{name}：回到工作姿态", "move", k)
        f0, f1, dur = CHIRP
        t = np.arange(int(dur * RATE)) / RATE
        f = f0 * (f1 / f0) ** (t / dur)  # exponential chirp
        phase = 2 * math.pi * f0 * dur / math.log(f1 / f0) * ((f1 / f0) ** (t / dur) - 1)
        ac = np.minimum(0.5 * r, V_CHIRP / (2 * math.pi * f) * 0.8)
        fade = np.clip(np.minimum(t, dur - t) / 1.0, 0.0, 1.0)
        p.add(work + np.outer(ac * fade * np.sin(phase), u), f"{name}：扫频 {f0:g}–{f1:g} Hz", "chirp", k)
        a = min(0.5 * r, 0.15)
        for v in (a, 0.0, -a, 0.0):  # fast small steps
            p.move(work + v * u, V_STEP, f"{name}：快速阶跃 {v:+.2f} rad", "step", k, 0.2)
            p.hold(1.0, f"{name}：快速阶跃（保持）", "step_hold", k)
        p.hold(0.5, "保持工作姿态")
    excite_t1 = p.n / RATE
    p.move(q0, V_MOVE, "回到起始姿态", "move", min_t=2.0)
    p.hold(0.5, "结束")
    q = p.array()
    v = np.abs(np.diff(q, axis=0)).max(axis=0) * RATE if len(q) > 1 else np.zeros(dim)
    reach = 0.0
    if check:
        col = collider(robot, ee)
        for kq in key_poses:
            poses = col.tree.fk({**fixed, **dict(zip(m["names"], map(float, kq)))})
            for link, pts in col.arm.items():
                pp, rr = poses[link]
                w = pts @ rr.T + pp
                reach = max(reach, float(np.hypot(w[:, 0], w[:, 1]).max()))
    return {"robot": robot, "end_effector": end_effector(robot, ee), "scale": scale, "joints": [k for k in joints if R[k] >= 0.03], "ranges": {str(k): round(R[k], 3) for k in joints},
            "names": m["names"], "q": q, "segments": p.segments, "duration": round(len(q) / RATE, 2), "ramp": round(ramp, 3),
            "excite": [round(excite_t0, 3), round(excite_t1, 3)], "max_speed": round(float(v.max()), 3),
            "start": q0.tolist(), "work": work.tolist(), "fixed": fixed, "lift": lift if lift is not None else ROBOTS[robot]["lift"]["preview"],
            "reach": round(reach, 2), "safe_radius": round(reach + SAFETY_MARGIN, 1), "notes": notes}


def gravity_ff(robot: str, q, fixed: dict | None = None, ee: str | None = None) -> np.ndarray:
    """Gravity feed-forward of the commanded joints at the commanded pose (base level, the end effector's masses), limited."""
    m = motors(robot)
    tau = tree(robot, ee).gravity_torques({**(fixed or {}), **dict(zip(m["names"], map(float, q)))}, m["names"])
    return np.clip(tau, -m["tau_limit"], m["tau_limit"])


def ff_table(robot: str, q: np.ndarray, fixed: dict | None = None, every: int = 10, ee: str | None = None,
             stop=None) -> np.ndarray:
    """Gravity feed-forward for every sample of ``q`` (computed every ``every`` samples, linear in between; vectorized
    inverse dynamics at rest = gravity_ff, in chunks). ``stop``: threading.Event, checked between the chunks
    (returns None when set)."""
    idx = np.arange(0, len(q), every)
    if idx[-1] != len(q) - 1:
        idx = np.append(idx, len(q) - 1)
    m = motors(robot)
    t = tree(robot, ee)
    vals = np.empty((len(idx), q.shape[1]))
    for a in range(0, len(idx), 2000):
        if stop is not None and stop.is_set():
            return None
        qs = q[idx[a:a + 2000]]
        Q = {n: qs[:, i] for i, n in enumerate(m["names"])}
        zero = {n: np.zeros(len(qs)) for n in m["names"]}
        vals[a:a + 2000] = np.clip(t.rnea(Q, zero, zero, m["names"], fixed).T, -m["tau_limit"], m["tau_limit"])
    out = np.empty((len(q), q.shape[1]))
    for j in range(q.shape[1]):
        out[:, j] = np.interp(np.arange(len(q)), idx, vals[:, j])
    return out


def preview(robot: str, plan: dict, fps: float = 20.0) -> dict:
    """Animation of the plan for the UI (launcher/web/arm3d.js poses the robot's URDF model): the commanded joints
    per frame, the fixed joints (lift), the segment list and the free radius the robot needs around it."""
    step = max(1, int(round(RATE / fps)))
    m = motors(robot)
    opts = joint_options(robot)
    hl = {str(o["index"]): o["joints"] for o in opts if o["index"] is not None}
    return {"robot": robot, "end_effector": plan.get("end_effector"), "label": ROBOTS[robot]["label"], "fps": RATE / step, "names": plan["names"],
            "q": np.round(plan["q"][::step], 4).tolist(), "fixed": plan["fixed"], "lift": plan["lift"],
            "segments": plan["segments"], "duration": plan["duration"], "excite": plan["excite"], "ranges": plan["ranges"],
            "joints": plan["joints"], "scale": plan["scale"], "max_speed": plan["max_speed"], "reach": plan["reach"],
            "safe_radius": plan["safe_radius"], "notes": plan["notes"], "highlight": hl,
            "joint_labels": [o["label"] for o in opts if o["index"] is not None],  # by option index (0..6 arms, then extras)
            "joint_options": opts,
            "has_waist": m["waist"] is not None, "motion_service": ROBOTS[robot]["motion_service"],
            "lift_preview": ROBOTS[robot]["lift"]["preview"]}


# ------------------------------------------------------------------------------------------------ self-collision
COLL_VOXEL = 0.02  # [m] occupancy grid of the body links
COLL_MARGIN = 1  # voxels the body occupancy is grown by (~2..4 cm clearance)
FLOOR_CLEAR = 0.05  # [m] arm points must stay this high above the floor
MID_CLEAR = 0.03  # [m] mirrored arms: each arm stays this far on its own side (the arms cannot meet)


def _sample_surface(verts, faces, density):
    """Points on the triangle surfaces (area weighted, ``density`` points per m^2, at least the vertices)."""
    tri = verts[faces]
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    n = int(min(60000, max(0, area.sum() * density)))
    if n == 0 or area.sum() <= 0:
        return verts
    rng = np.random.default_rng(0)
    idx = rng.choice(len(tri), n, p=area / area.sum())
    r1, r2 = rng.random(n), rng.random(n)
    s = np.sqrt(r1)
    pts = (1 - s)[:, None] * tri[idx, 0] + (s * (1 - r2))[:, None] * tri[idx, 1] + (s * r2)[:, None] * tri[idx, 2]
    return np.vstack([verts, pts])


class Collider:
    """Arm vs body / floor / mid-plane checks of a robot from its visual meshes (launcher/urdf_model.py)."""

    def __init__(self, robot: str, ee: str | None = None):
        import base64

        from launcher import urdf_model

        t = tree(robot, ee)
        model = urdf_model.cached(urdf_path(robot, ee))
        meshes = []
        for m in model["meshes"]:
            v = np.frombuffer(base64.b64decode(m["p"]), np.float32).reshape(-1, 3).astype(np.float64)
            f = np.frombuffer(base64.b64decode(m["i"]), np.uint32).reshape(-1, 3).astype(np.int64)
            meshes.append((v, f))
        roots = {s: t.by_name[f"{s}_shoulder_pitch_joint"] for s in ("left", "right")}
        self.side = {}  # arm link -> "left" / "right"
        for n in t.links:
            for s, r in roots.items():
                if t._below(n, r):
                    self.side[n] = s
        # the first two arm links sit in the shoulder: not checked against the body; the upper arm hangs close to
        # the torso it is attached to (a few cm, G1-D): not checked against that link (an arm swinging in is caught
        # by the mid-plane check), only against the rest of the body
        skip = set()
        self.skip_pairs = set()
        for s in ("left", "right"):
            skip.add(roots[s])
            skip.add(t.by_name[f"{s}_shoulder_roll_joint"])
            torso = t.joints[roots[s]]["parent"]
            self.skip_pairs.add((t.by_name[f"{s}_shoulder_yaw_joint"], torso))
        arm_pts, body_pts = {}, {}
        for vis in model["visuals"]:
            link = vis["link"]
            v, f = meshes[vis["mesh"]]
            r = _rpy(*vis["rpy"])
            pts_mesh = v @ r.T + np.asarray(vis["xyz"])
            if link in self.side:
                if link in skip:
                    continue
                pts = _sample_surface(pts_mesh, f, 2500.0)  # ~1 point / 4 cm^2
                if len(pts) > 1500:
                    pts = pts[np.random.default_rng(1).choice(len(pts), 1500, replace=False)]
                arm_pts.setdefault(link, []).append(pts)
            else:
                body_pts.setdefault(link, []).append(_sample_surface(pts_mesh, f, 10000.0))  # ~1 / cm^2
        self.arm = {k: np.vstack(v) for k, v in arm_pts.items()}
        # mid-plane of the arms: the sagittal plane of the link both shoulders hang on (it turns with the waist yaw),
        # half way between the shoulders (the link origin is not always on it, e.g. H2-D)
        self.mid_link = t.joints[roots["left"]]["parent"]
        p0 = t.fk({})
        pm, rm = p0[self.mid_link]
        self.mid_y = float(np.mean([((p0[roots[s]][0] - pm) @ rm)[1] for s in ("left", "right")]))
        self.body = {}
        off = np.array([(i, j, k) for i in range(-COLL_MARGIN, COLL_MARGIN + 1) for j in range(-COLL_MARGIN, COLL_MARGIN + 1)
                        for k in range(-COLL_MARGIN, COLL_MARGIN + 1)])
        for link, ps in body_pts.items():
            cells = np.unique(np.floor(np.vstack(ps) / COLL_VOXEL).astype(np.int64), axis=0)
            grown = np.unique((cells[:, None, :] + off[None]).reshape(-1, 3), axis=0)
            self.body[link] = np.sort(self._key(grown))
        self.tree = t

    @staticmethod
    def _key(c):
        c = c + 2 ** 20
        return (c[:, 0] << 42) | (c[:, 1] << 21) | c[:, 2]

    def floor_z(self, q: dict) -> float:
        """Floor height in the root frame: the lowest body point (wheels / casters) at joint positions ``q``."""
        poses = self.tree.fk(q)
        lo = np.inf
        for link, keys in self.body.items():
            p, r = poses[link]
            cells = np.stack([((keys >> 42) & 0x1FFFFF), ((keys >> 21) & 0x1FFFFF), (keys & 0x1FFFFF)], axis=1) - 2 ** 20
            w = p[None] + (cells * COLL_VOXEL) @ r.T
            lo = min(lo, float(w[:, 2].min()))
        return lo + (COLL_MARGIN + 0.5) * COLL_VOXEL  # the grown cells reach below the surface

    def check(self, q: dict, floor_z: float, ignore=()) -> list:
        """Collisions at joint positions ``q``: [(arm link, what)], what = body link / "floor" / "midline"."""
        poses = self.tree.fk(q)
        pm, rm = poses[self.mid_link]
        out = []
        for link, pts in self.arm.items():
            p, r = poses[link]
            w = pts @ r.T + p
            side = self.side[link]
            if (w[:, 2] < floor_z + FLOOR_CLEAR).any() and (link, "floor") not in ignore:
                out.append((link, "floor"))
            y = ((w - pm) @ rm)[:, 1] - self.mid_y  # lateral position from the arms' mid-plane
            if ((y < MID_CLEAR) if side == "left" else (y > -MID_CLEAR)).any() and (link, "midline") not in ignore:
                out.append((link, "midline"))
            for body, keys in self.body.items():
                if (link, body) in ignore or (link, body) in self.skip_pairs:
                    continue
                pb, rb = poses[body]
                local = (w - pb) @ rb
                k = self._key(np.floor(local / COLL_VOXEL).astype(np.int64))
                i = np.searchsorted(keys, k)
                i = np.clip(i, 0, len(keys) - 1)
                if (keys[i] == k).any():
                    out.append((link, body))
        return out


_COLLIDERS: dict = {}


def collider(robot: str, ee: str | None = None) -> Collider:
    key = (robot, end_effector(robot, ee))
    if key not in _COLLIDERS:
        _COLLIDERS[key] = Collider(robot, ee)
    return _COLLIDERS[key]
