# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""move_ee: both arms to TCP goal poses with the two-arm reach policy (arm_reach/), over Unitree DDS.

Runs in the DDS worker (launcher/dds_worker.py), ABOVE the robot's DDS interface: it reads rt/lowstate (+ the waist
pitch / lift / hand state topics), steps the policy every policy_dt (20 ms) of the ROBOT's clock and publishes
rt/lowcmd - the same messages to the simulator (DDS domain 1) and to a real robot (domain 0), so what is debugged in
the simulation is what runs on the robot. Time base: the rt/lowstate tick [ms] (the simulator publishes its simulated
time there, the real robot its own clock), never the wall clock: durations / timeouts / settling are robot time, the
policy gets exactly the 50 Hz it was trained for although the simulator runs slower than real time.

Model convention <-> robot DDS layout (per robot type; the policy uses the real G1-D layout of g1d_scene_starter):
model slot 12 = waist yaw, 14 = waist pitch (model sign), 15..21 left arm, 22..28 right arm, head 29 / 30.
  G1-D    waist yaw lowcmd 12 (held, kp 100 kd 2), pitch from rt/waistpitchstate, Dex1 on lowcmd 31 / 33 (held)
  H2-D    no waist yaw, pitch rt/waistpitchstate (model = -robot), head 29 / 30 held, Dex1 external (rt/dex1/*)
  R1-A7-D waist yaw lowcmd 13 (held, kp 50 kd 3), no waist pitch, head 29 / 30 held, Dex1 on lowcmd 31 / 33 (held)
The holds and gains are the ones of the calibration's arm excitation (launcher/arm_excite.py ROBOTS, = unirobot);
like unirobot every lowcmd carries all upper-body motors (a slot left at mode 0 goes limp on the real robot).

Goals (asynchronous, like a ROS 2 action): ``goal`` accepted -> executing -> succeeded | aborted (reason) |
canceled | preempted (a newer goal). Success: every commanded arm within the tolerance for ``settle`` s. After the
goal the arms keep holding (the policy keeps running with the same goals, avoiding the body / other arm) until
``release`` or the next goal; abort / cancel switch to holding the measured pose. Feedback (TCP error per arm, safety
layer activity, clearances, robot time, real-time factor) is updated every policy step.

Unreachable goals: a goal the arm stops approaching (no progress of the TCP error for ``stall_timeout`` s robot time,
default 2.5) is aborted as "stalled" with the remaining error, the arm joints at their limits and the body posture -
instead of waiting for the whole timeout (a pose that the arm cannot take at this lift height / waist angle).

TCP: ``tcp_offset`` [m] moves the commanded point along the gripper's approach axis from the default TCP (the grasp
centre between the finger pads), within the range the package was trained for (finger root .. just behind the tips);
it stays until changed and is reported with every goal / TCP pose.

Other motors while the arms are held (``set_holds``): the grippers wired to the body (lowcmd 31 / 33), the waist and
the head are part of this session's rt/lowcmd, so they are commanded THROUGH the session (ramped in robot time) -
a second rt/lowcmd writer would fight it. The launcher routes set_joint_positions / set_gripper here while a
session runs.

Reachability pre-check: for every new goal the model first predicts the arm's goal configuration (its config net -
the model's "IK"). For a reachable pose that configuration's forward kinematics is within centimetres of the goal
(median 5 mm / 1.5 deg, 99 % within 30 mm / 10 deg, measured offline 2026-11-27); for a pose the arm cannot take it
is a meaningless configuration at the joint limits, tens of centimetres off - and the policy would FOLLOW it (both
arms swung behind the body for a goal 0.4 m below the shoulder). Such goals are refused before anything moves; goals
at the edge of the reach are accepted with a warning (``reachability`` of the goal).

Real robot: not enabled yet (UNSUPPORTED_CAPABILITY) - the R1-A7-D's real I/O and the H2-D's waist-pitch hold are
not validated, and a real session needs the gain ramp-in / release of the arm excitation and an operator
confirmation. The structure is the same (target = "real" selects the side).
"""
from __future__ import annotations

import itertools
import threading
import time
from typing import Optional

import numpy as np

from launcher import dds_msgs as M
from launcher import robot_profiles as P

N_SLOTS = 35
RIGHT_SLOTS, LEFT_SLOTS = tuple(range(22, 29)), tuple(range(15, 22))
DEX1_Q_OPEN = 5.4
DEX1_HOLD = (5.0, 0.05)  # kp, kd of the internally wired Dex1 (unirobot / g1d_deploy io_dds)
INTERNAL_DEX1 = {"g1d": {"right": 33, "left": 31}, "r1a7d": {"right": 33, "left": 31}}  # lowcmd slots
WAIST_PITCH_STATE = "rt/waistpitchstate"
STALE_S = {"sim": 3.0, "real": 0.3}  # rt/lowstate older than this [wall s]: the state is lost
# Lost state: the real robot's session stops at once (the arm cannot be watched). The simulator's session PAUSES (the
# simulator keeps applying the last command, its arms hold) and goes on when the state is back within this time -
# a simulator that stalls for a few seconds (loading, a hiccup of the network DDS runs on) does not drop the goal
STALE_RESUME_S = {"sim": 120.0, "real": 0.0}
MAX_FOLLOW_ERROR = 0.5  # [rad] measured arm joint vs its command -> abort, hold (g1d_deploy BimanualController)
# [m / rad] beyond the trained lift / waist range -> refuse / abort. 0.05: a waist that rests against its lower stop
# (G1-D: -0.03 rad under the torso's weight, trained from 0) is still the trained posture for the policy
POSTURE_MARGIN = 0.05
STALL_S = 2.5  # [s robot time] no progress of the TCP error for this long -> the goal is aborted as stalled
STALL_MIN_S = 1.0  # not before this long after the goal started
STALL_PROGRESS = (1.0, 0.5)  # [mm, deg] an error must drop by this much to count as progress
LIMIT_MARGIN = 0.03  # [rad] an arm joint this close to its limit is reported with a stalled goal
# reachability pre-check: FK error of the predicted goal configuration [mm, deg]
REACH_REFUSE = (120.0, 40.0)  # beyond: the goal is refused (reachable goals: max 61 mm / 18 deg in 500; unreachable: 500+ mm)
GOAL_IN_OBSTACLE_SLACK = 0.008  # [m] the goal configuration may be this far inside the obstacle margin (prediction error)
CONTACT_FOLLOW_ERROR = 0.04  # [rad] a stalled arm this far behind its command is pushing against something
# measured 2026-11-27 (G1-D, 40 goals): predictions within ~10 mm / 3 deg were reached; 14 mm / 5.8 deg, 18 / 9.2,
# 21 / 2.5 and 27 / 4.9 all stopped short (wrist at a limit) - above this the goal is reported as `edge`
REACH_WARN = (12.0, 4.0)
EXTRA_HOLD_GAINS = (60.0, 1.5)  # kp, kd of a motor the session did not hold before (set_holds; as lowcmd_hold)
HISTORY = 50
JOINT_NAMES = [f"{s}_{j}" for s in ("right", "left") for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw",
                                                               "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]  # finished goals kept for get_goal

_ids = itertools.count(1)


def _quat_matrix(q):
    x, y, z, w = (float(v) for v in q)
    n = (x * x + y * y + z * z + w * w) ** 0.5 or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _matrix_quat(R) -> list:
    t = float(R[0, 0] + R[1, 1] + R[2, 2])
    if t > 0:
        s_ = (t + 1.0) ** 0.5 * 2
        q = [(R[2, 1] - R[1, 2]) / s_, (R[0, 2] - R[2, 0]) / s_, (R[1, 0] - R[0, 1]) / s_, 0.25 * s_]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s_ = (1.0 + R[0, 0] - R[1, 1] - R[2, 2]) ** 0.5 * 2
        q = [0.25 * s_, (R[0, 1] + R[1, 0]) / s_, (R[0, 2] + R[2, 0]) / s_, (R[2, 1] - R[1, 2]) / s_]
    elif R[1, 1] > R[2, 2]:
        s_ = (1.0 + R[1, 1] - R[0, 0] - R[2, 2]) ** 0.5 * 2
        q = [(R[0, 1] + R[1, 0]) / s_, 0.25 * s_, (R[1, 2] + R[2, 1]) / s_, (R[0, 2] - R[2, 0]) / s_]
    else:
        s_ = (1.0 + R[2, 2] - R[0, 0] - R[1, 1]) ** 0.5 * 2
        q = [(R[0, 2] + R[2, 0]) / s_, (R[1, 2] + R[2, 1]) / s_, 0.25 * s_, (R[1, 0] - R[0, 1]) / s_]
    return [round(float(v), 6) for v in q]


class ReachError(RuntimeError):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


class ReachExecutor:
    def __init__(self, worker, emit):
        self.w = worker
        self.emit = emit  # the worker's event output (stdout JSON lines)
        self.robot, self.ee = worker.robot, worker.ee
        self.pol = None
        self.package = None
        self.lock = threading.RLock()
        self.goals: dict = {}  # id -> goal record (active + recent)
        self.active: Optional[dict] = None  # the goal being executed / held
        self.session: Optional[dict] = None  # {"side", "stop", "thread", "info", "holds", "ramps"}
        self.tcp_offset = [0.0, 0.0]  # right, left [m] along the approach axis from the default TCP
        self.probe = None  # a second instance of the policy for the reachability pre-check (never commands anything)

    # ------------------------------------------------------------------ policy
    def _policy(self):
        if self.pol is not None:
            return self.pol
        import arm_reach

        if self.ee not in (None, "", "dex1"):
            raise ReachError("UNSUPPORTED_CAPABILITY", f"move_ee: no reach policy for end effector {self.ee!r} "
                                                       "(packages exist for Dex1 only)")
        pkg = arm_reach.DEFAULT_PACKAGE.get(self.robot)
        if pkg is None:
            raise ReachError("UNSUPPORTED_CAPABILITY", f"move_ee: no reach policy for robot {self.robot!r}")
        try:
            self.pol = arm_reach.load_policy(pkg, "onnx")
        except ImportError:  # no onnxruntime in this environment: the TorchScript package
            self.pol = arm_reach.load_policy(pkg, "torch")
        self.package = pkg
        return self.pol

    # ------------------------------------------------------------------ robot <-> model
    def _cfg(self):
        from launcher import arm_excite as AE

        return AE.ROBOTS[self.robot]

    def state(self, side_name: str) -> Optional[dict]:
        """Measured state in the model convention, or None when rt/lowstate is not fresh."""
        side = self.w.sides[side_name]
        now = time.time()
        ls = side.last.get("rt/lowstate")
        if not ls or now - ls[0] > STALE_S[side_name]:
            return None
        q_raw = np.asarray(ls[1]["q"], float)
        dq_raw = np.asarray(ls[1]["dq"], float)
        n = min(N_SLOTS, len(q_raw))
        mq, mdq = np.zeros(N_SLOTS), np.zeros(N_SLOTS)
        for s in RIGHT_SLOTS + LEFT_SLOTS + tuple(self._extra_slots()):
            if s < n:
                mq[s], mdq[s] = q_raw[s], dq_raw[s]
        w = self._cfg()["waist"]
        if w and w["slot"] < n:  # waist yaw: robot slot -> model slot 12
            mq[12], mdq[12] = q_raw[w["slot"]], dq_raw[w["slot"]]
        sign = self._pitch_sign()
        if sign is not None:
            wp = side.last.get(WAIST_PITCH_STATE)
            if wp and now - wp[0] < 1.0:
                mq[14], mdq[14] = sign * wp[1]["q"][0], sign * wp[1]["dq"][0]
            elif self.robot == "g1d" and n > 14:
                mq[14], mdq[14] = q_raw[14], dq_raw[14]
        lift = self._lift(side, now)
        grip = self._grippers(side, q_raw, now)
        return {"q": mq, "dq": mdq, "lift": lift, "grippers": grip, "tick": int(ls[1].get("tick", 0)),
                "mode_machine": int(ls[1].get("mode_machine", 0)), "q_raw": list(q_raw), "t": ls[0]}

    def _extra_slots(self):
        from arm_reach.core.robot_spec import SPEC

        return [int(s) for s in (SPEC.dds.get("extra_joint_slots") or {}).values()]

    def _pitch_sign(self) -> Optional[float]:
        if self.robot == "r1a7d":
            return None  # no waist pitch (virtual joint, 0)
        from arm_reach.core.robot_spec import SPEC

        wp = SPEC.dds.get("waist_pitch")
        return float(wp.get("sign", 1.0)) if isinstance(wp, dict) else 1.0

    def _lift(self, side, now) -> list:
        b = P.get_robot(self.robot).get("base") or {}
        last = side.last.get(b.get("lift_state_topic"))
        h = 0.0
        if last and now - last[0] < 2.0:
            h = float(P.base_state_values(self.robot, self.w.gear, b["lift_state_topic"], last[1]).get("height", 0.0))
        prev = getattr(self, "_lift_prev", None)
        v = 0.0
        if prev and last and last[0] > prev[0] + 1e-3:
            v = (h - prev[1]) / (last[0] - prev[0]) * self._rtf_inv()
        if last:
            self._lift_prev = (last[0], h)
        return [h, v]

    def _rtf_inv(self) -> float:
        info = (self.session or {}).get("info") or {}
        rtf = info.get("rtf") or 1.0
        return 1.0 / max(0.05, rtf)

    def _grippers(self, side, q_raw, now) -> list:
        out = []
        slots = INTERNAL_DEX1.get(self.robot)
        for s in ("right", "left"):
            if slots and slots[s] < len(q_raw):
                out.append(float(np.clip(q_raw[slots[s]] / DEX1_Q_OPEN, 0.0, 1.0)))
                continue
            st = side.last.get(f"rt/dex1/{s}/state")
            out.append(float(np.clip(st[1]["q"][0] / DEX1_Q_OPEN, 0.0, 1.0)) if st and now - st[0] < 1.0 and st[1]["q"] else 1.0)
        return out

    def _holds(self, st: dict) -> dict:
        """Motors besides the arms, held where they were at the start of the session: slot -> (q, kp, kd, tau)."""
        cfg, q = self._cfg(), st["q_raw"]
        out = {}
        w = cfg["waist"]
        if w and w["slot"] < len(q):
            out[w["slot"]] = (q[w["slot"]], w["kp"], w["kd"], 0.0)
        for slot, (kp, kd) in cfg["hold"].items():
            if slot < len(q):
                out[int(slot)] = (q[slot], kp, kd, 0.0)
        for s in (INTERNAL_DEX1.get(self.robot) or {}).values():
            if s < len(q):
                out[s] = (q[s], *DEX1_HOLD, 0.0)
        return out

    def _lowcmd(self, target14, holds: dict, st: dict, tau: Optional[dict] = None):
        kp, kd = self.pol.cfg.kp, self.pol.cfg.kd  # right arm, then left arm (as the targets)
        motors = dict(holds)
        for k, slot in enumerate(RIGHT_SLOTS + LEFT_SLOTS):
            motors[slot] = (float(target14[k]), float(kp[k]), float(kd[k]), float((tau or {}).get(slot, 0.0)))
        return M.lowcmd_motors(st["q_raw"], motors, st["mode_machine"])

    def _hold_gravity(self, st) -> dict:
        """Gravity feed-forward [N m] per arm lowcmd slot at the measured pose (a stop holds the measured joints: a
        plain PD would sag under the arm's weight, H2-D wrists kp 40: ~1 cm); the calibration's model
        (launcher/arm_excite.py gravity_ff: URDF, lift, waist pitch, the hand's masses). {} if unavailable."""
        from launcher import arm_excite as AE
        from arm_reach.core.robot_spec import SPEC

        try:
            m = AE.motors(self.robot)
            q = [st["q_raw"][s] if s < len(st["q_raw"]) else 0.0 for s in m["slots"]]
            fixed = dict(AE.lift_joints(self.robot, st["lift"][0]))
            if self._pitch_sign() is not None:
                fixed[SPEC.waist_pitch_joint] = float(st["q"][14])
            tau = AE.gravity_ff(self.robot, q, fixed, self.ee or "dex1")
            return {s: float(t) for s, t in zip(m["slots"], tau) if s in RIGHT_SLOTS + LEFT_SLOTS}
        except Exception as e:  # noqa: BLE001
            self.emit({"type": "error", "msg": f"move_ee: no gravity feed-forward for the hold ({e})"})
            return {}

    def _posture_problem(self, st) -> Optional[str]:
        tr = self.pol.cfg.trained
        vals = {"lift_range": st["lift"][0], "waist_pitch_range": st["q"][14], "waist_yaw_range": st["q"][12]}
        for key, v in vals.items():
            lo, hi = tr[key]
            if not (lo - POSTURE_MARGIN <= v <= hi + POSTURE_MARGIN):
                return f"{key.replace('_range', '')} {v:.3f} outside the trained range [{lo}, {hi}]"
        return None

    # ------------------------------------------------------------------ TCP offset (the policy's tool)
    def tcp_range(self) -> list:
        """[lo, hi] [m] of the TCP offset the package was trained for ([0, 0]: the default TCP only)."""
        from arm_reach.core.robot_spec import SPEC

        if not self.pol.cfg.raw.get("tool_random", False):
            return [0.0, 0.0]
        r = (SPEC.task or {}).get("tool_x_range") or [0.0, 0.0]
        return [float(r[0]), float(r[1])]

    def _set_tcp_offset(self, value) -> None:
        """value: a number (both arms) or {"right": x, "left": x} (an arm left out keeps its offset)."""
        if isinstance(value, dict):
            unknown = [k for k in value if k not in ("right", "left")]
            if unknown:
                raise ReachError("INVALID_ARGUMENT", f"tcp_offset: unknown key {unknown} (right / left)")
            new = [self.tcp_offset[a] if value.get(k) is None else value[k] for a, k in enumerate(("right", "left"))]
        else:
            new = [value, value]
        try:
            new = [float(x) for x in new]
        except (TypeError, ValueError):
            raise ReachError("INVALID_ARGUMENT", "tcp_offset: a number [m] or {right: m, left: m}")
        lo, hi = self.tcp_range()
        bad = [x for x in new if not np.isfinite(x) or x < lo - 1e-9 or x > hi + 1e-9]
        if bad:
            raise ReachError("INVALID_ARGUMENT", f"tcp_offset {bad[0]:g} m outside the range this package was trained "
                                                 f"for [{lo:g}, {hi:g}] m along the approach axis (0 = grasp centre "
                                                 "between the pads, + towards the finger tips)")
        if new != self.tcp_offset:
            for a in range(2):  # the policy's convention: each arm's tool in its own default TCP frame
                self.pol.set_tool(a, (new[a], 0.0, 0.0))
            self.tcp_offset = new

    def tcp_info(self) -> dict:
        out = {"offset_m": {"right": round(self.tcp_offset[0], 4), "left": round(self.tcp_offset[1], 4)},
               "range_m": self.tcp_range() if self.pol is not None else None,
               "note": "offset of the commanded point along the approach axis from the package's default TCP"}
        geo = self._gripper_geometry()
        if geo:
            # where the gripper is relative to the point that move_ee / get_ee_pose talk about (per arm: the offsets
            # may differ): an object is held when it sits between the pads
            out["gripper"] = {
                side: {"pads_from_commanded_point_m": [round(geo["pads"][0] - off, 4), round(geo["pads"][1] - off, 4)],
                       "pad_centre_from_commanded_point_m": round(0.5 * (geo["pads"][0] + geo["pads"][1]) - off, 4),
                       "fingertip_from_commanded_point_m": round(geo["tip"] - off, 4)}
                for side, off in (("right", self.tcp_offset[0]), ("left", self.tcp_offset[1]))}
            out["gripper"].update(pad_width_m=geo["width"], max_opening_m=geo["opening"],
                                  note="along the approach axis (+ towards the fingertips), from the finger meshes of "
                                       "the URDF. Put the object's centre at the pad centre: tcp_offset = "
                                       f"{geo['centre']:+.3f} makes the commanded point the pad centre"
                                       + ("" if out["range_m"] is None or out["range_m"][0] <= geo["centre"] <= out["range_m"][1]
                                          else " (outside the trained range: aim the goal instead)"))
        return out

    def _gripper_geometry(self):
        """Finger pads relative to the package's default TCP, along the approach axis (launcher/gripper_geometry.py);
        None when the gripper is not two prismatic fingers or the meshes are not there."""
        if not hasattr(self, "_grip_geo"):
            self._grip_geo = None
            try:
                from arm_reach.core.robot_spec import SPEC
                from launcher.gripper_geometry import pad_span

                g = pad_span(SPEC.urdf, SPEC.ee_base_link)
                if g:
                    t = float(SPEC.tcp_offset[g["axis"]])
                    self._grip_geo = {"pads": [g["pads_x"][0] - t, g["pads_x"][1] - t], "tip": g["tip_x"] - t,
                                      "centre": round(0.5 * (g["pads_x"][0] + g["pads_x"][1]) - t, 4),
                                      "width": g["width"], "opening": round(2.0 * g["half_gap_open"], 4)}
            except Exception as e:  # noqa: BLE001
                self.emit({"type": "error", "msg": f"move_ee: gripper geometry unavailable ({type(e).__name__}: {e})"})
        return self._grip_geo

    # ------------------------------------------------------------------ reachability pre-check
    def check(self, c: dict) -> dict:
        """Reachability of candidate goal poses at the present body posture, nothing moves: {"poses": [{"arm": right |
        left, "pos", "quat_xyzw"}, ...], "tcp_offset": optional} -> per pose the verdict of ``reachability`` (each
        pose alone, the other arm where it is). For choosing an approach direction / a standoff before moving."""
        side = c.get("target") or "sim"
        if side not in self.w.sides:
            raise ReachError("INVALID_SIM_STATE", "simulator not connected")
        poses = c.get("poses") or []
        if not poses or len(poses) > 256:
            raise ReachError("INVALID_ARGUMENT", "check_reach: poses [{arm: right | left, pos [3], quat_xyzw [4]}] (1..256)")
        with self.lock:
            pol = self._policy()
            st = self.state(side)
            if st is None:
                raise ReachError("INVALID_SIM_STATE", self.w.link_problem(side) or f"no fresh rt/lowstate from the {side}")
            # "what if the body stood like this": the lift height / waist angles of the question instead of the
            # measured ones (the poses are in the base frame, which does not move with them). Nothing moves.
            body = c.get("body") or {}
            hypothetical = False
            if body:
                tr = pol.cfg.trained
                st = dict(st)
                q = np.array(st["q"], float)
                for key, rng in (("lift", "lift_range"), ("waist_pitch", "waist_pitch_range"), ("waist_yaw", "waist_yaw_range")):
                    if body.get(key) is None:
                        continue
                    try:
                        v = float(body[key])
                    except (TypeError, ValueError):
                        raise ReachError("INVALID_ARGUMENT", f"check_reach: body.{key}: a number")
                    lo, hi = tr[rng]
                    if not (lo - 1e-6 <= v <= hi + 1e-6):
                        raise ReachError("INVALID_ARGUMENT", f"check_reach: body.{key} {v:g} outside the range the reach "
                                                             f"policy works in [{lo}, {hi}]")
                    hypothetical = True
                    if key == "lift":
                        st["lift"] = [v] + [float(x) for x in list(st["lift"])[1:]]
                    else:
                        q[14 if key == "waist_pitch" else 12] = v
                unknown = [k for k in body if k not in ("lift", "waist_pitch", "waist_yaw")]
                if unknown:
                    raise ReachError("INVALID_ARGUMENT", f"check_reach: body: unknown key {unknown} (lift, waist_pitch, waist_yaw)")
                st["q"] = q
            offsets = list(self.tcp_offset)
            if c.get("tcp_offset") is not None:
                old = list(self.tcp_offset)
                self._set_tcp_offset(c["tcp_offset"])  # validates the range
                offsets = list(self.tcp_offset)
                self._set_tcp_offset({"right": old[0], "left": old[1]})  # the running session keeps its own
            out = []
            for i, pz in enumerate(poses):
                try:
                    arm = {"right": 0, "left": 1}[pz.get("arm", "right")]
                    pos = np.asarray(pz["pos"], float).reshape(3)
                    quat = np.asarray(pz["quat_xyzw"], float).reshape(4)
                    quat = quat / np.linalg.norm(quat)
                except (KeyError, TypeError, ValueError):
                    raise ReachError("INVALID_ARGUMENT", f"check_reach: poses[{i}]: {{arm: right | left, pos [3], quat_xyzw [4]}}")
                goals = np.full((2, 7), np.nan)
                goals[arm, :3], goals[arm, 3:] = pos, quat
                r = self.reachability(st, goals, None, offsets).get(("right", "left")[arm])
                out.append({"arm": ("right", "left")[arm], "pos": [round(float(x), 4) for x in pos],
                            "quat_xyzw": [round(float(x), 5) for x in quat], **(r or {"verdict": "unknown"})})
            return {"poses": out, "tcp_offset_m": {"right": round(offsets[0], 4), "left": round(offsets[1], 4)},
                    "body": {"lift": round(st["lift"][0], 4), "waist_pitch": round(float(st["q"][14]), 4),
                             "waist_yaw": round(float(st["q"][12]), 4), "hypothetical": hypothetical},
                    "body_ranges": {k.replace("_range", ""): [float(x) for x in v] for k, v in pol.cfg.trained.items()
                                    if k in ("lift_range", "waist_pitch_range", "waist_yaw_range")},
                    "limits": {"unreachable_above": {"pos_mm": REACH_REFUSE[0], "rot_deg": REACH_REFUSE[1]},
                               "edge_above": {"pos_mm": REACH_WARN[0], "rot_deg": REACH_WARN[1]}}}

    def reachability(self, st: dict, goals: np.ndarray, obstacles=None, offsets=None) -> dict:
        """Per commanded arm: how far the forward kinematics of the model's predicted goal configuration is from
        the goal ({"pos_mm", "rot_deg", "joints_at_limit", "verdict": ok | edge | unreachable}). See the module
        docstring; {} when the check is not available."""
        try:
            if self.probe is None:
                import arm_reach

                self.probe = arm_reach.load_policy(self.package, "onnx" if type(self.pol.actor).__module__.startswith("arm_reach.backends") else "torch")
            probe = self.probe
            probe.reset()
            for a in range(2):
                probe.set_tool(a, ((offsets or self.tcp_offset)[a], 0.0, 0.0))
            probe.step(st["q"], np.zeros_like(st["dq"]), st["lift"], st["grippers"], goals, None)
            qh = probe.q_hint[0].numpy().astype(float)  # [2, 7] right, left
            mq = np.array(st["q"], float)
            mq[list(RIGHT_SLOTS)], mq[list(LEFT_SLOTS)] = qh[0], qh[1]
            rows = probe.tcp_pose(mq, st["lift"], st["grippers"])
            f = self.pol.cfg.raw.get("filter") or {}
            lo, hi = np.asarray(f.get("lo", []), float).reshape(-1), np.asarray(f.get("hi", []), float).reshape(-1)
            out = {}
            for a, key in enumerate(("right", "left")):
                if np.isnan(goals[a]).any():
                    continue
                pos = 1000.0 * float(np.linalg.norm(np.asarray(rows[a][:3]) - goals[a, :3]))
                dot = abs(float(np.dot(np.asarray(rows[a][3:]), goals[a, 3:] / np.linalg.norm(goals[a, 3:]))))
                rot = float(np.degrees(2.0 * np.arccos(min(1.0, dot))))
                at = ([JOINT_NAMES[7 * a + k] for k in range(7) if qh[a, k] < lo[7 * a + k] + LIMIT_MARGIN
                       or qh[a, k] > hi[7 * a + k] - LIMIT_MARGIN] if len(lo) == 14 else [])
                verdict = ("unreachable" if pos > REACH_REFUSE[0] or rot > REACH_REFUSE[1] else
                           "edge" if pos > REACH_WARN[0] or rot > REACH_WARN[1] else "ok")
                out[key] = {"pos_mm": round(pos, 1), "rot_deg": round(rot, 1), "joints_at_limit": at, "verdict": verdict}
            # the safety layer keeps the arm a margin away from the caller's obstacle boxes: a goal pose inside that
            # margin is never reached (the arm stops short). Clearance of the predicted goal configuration (the arms
            # that are not commanded stay where they are); only where the prediction is at the goal
            if obstacles is not None and len(obstacles) and out and all(v["verdict"] == "ok" for v in out.values()):
                mq2 = np.array(st["q"], float)
                for a, slots in enumerate((RIGHT_SLOTS, LEFT_SLOTS)):
                    if not np.isnan(goals[a]).any():
                        mq2[list(slots)] = qh[a]
                probe.reset()
                probe.step(mq2, np.zeros_like(st["dq"]), st["lift"], st["grippers"], None, obstacles)
                clear = float(probe.last_info["min_obstacle_clear"])
                margin = float((self.pol.cfg.cbf or {}).get("margin", 0.0))
                for v in out.values():
                    v["goal_obstacle_clearance_m"] = round(clear, 3)
                    v["obstacle_margin_m"] = round(margin, 3)
                    if clear < margin - GOAL_IN_OBSTACLE_SLACK:
                        v["verdict"] = "in_obstacle"
            return out
        except Exception as e:  # noqa: BLE001 - the check must never stop a goal by failing itself
            self.emit({"type": "error", "msg": f"move_ee: reachability pre-check unavailable ({type(e).__name__}: {e})"})
            return {}

    def _stall_cause(self, fb: dict, limits: list, follow: float, follow_joint, has_obstacles: bool):
        """Why a goal stopped getting closer: (cause, sentence, advice). The causes need different reactions - a contact
        or an obstacle box is not a pose out of reach."""
        cb = self.pol.cfg.cbf or {}
        near = 0.006
        if follow >= CONTACT_FOLLOW_ERROR:
            return ("contact", f"the arm does not follow its command ({follow_joint} is {follow:.2f} rad behind): it is "
                    "pushing against something in the scene (the gripper, the wrist camera housing or the forearm "
                    "touches an object / an edge) - the pose itself may be reachable",
                    "Back off the way you came, then approach on a path that clears it (another rotation about the "
                    "approach axis moves the camera housing to the other side), or stop higher.")
        if has_obstacles and cb.get("enabled") and fb["min_obstacle_clearance_m"] <= float(cb.get("margin", 0.0)) + near:
            return ("obstacle", f"the safety layer holds the arm {fb['min_obstacle_clearance_m']:.3f} m from an obstacle "
                    f"box of this call (it keeps {float(cb.get('margin', 0.0)):.3f} m): the box is in the way of this goal",
                    "Shrink / move the box, pass over it through a higher waypoint, or leave it out for the last approach.")
        if cb.get("enabled") and fb["min_self_clearance_m"] <= float(cb.get("self_margin", 0.0)) + near:
            return ("self_collision", f"the safety layer holds the arm {fb['min_self_clearance_m']:.3f} m from the robot's "
                    "own body: the goal needs the arm closer to the body than allowed",
                    "Move the goal away from the body, or change the lift / waist so that the body is out of the way.")
        if cb.get("enabled") and fb["min_arm_clearance_m"] <= float(cb.get("arm_margin", 0.0)) + near:
            return ("other_arm", f"the safety layer holds the arms {fb['min_arm_clearance_m']:.3f} m apart: the other arm "
                    "is in the way", "Move the other arm away first.")
        if limits:
            return ("joint_limit", f"arm joints at a limit ({', '.join(limits)}): this pose is not "
                    "reachable at the present body posture",
                    "Try another approach direction, or change the lift / waist / base position.")
        return ("unreachable", "no joint is at a limit and nothing holds the arm back: the model does not find a way to "
                "this pose at the present body posture (edge of the reach)",
                "Try another approach direction, or change the lift / waist / base position.")

    # ------------------------------------------------------------------ other motors of the session's rt/lowcmd
    def hold_slots_allowed(self) -> list:
        """lowcmd slots besides the arms that may be commanded through a session (waist, head, internal grippers)."""
        motors = P.get_robot(self.robot).get("motors") or {}
        return sorted(int(i) for i, name in motors.items()
                      if int(i) not in RIGHT_SLOTS + LEFT_SLOTS and "(" not in str(name))

    def set_holds(self, c: dict) -> dict:
        """Move motors of the running session's rt/lowcmd that are not arm joints: {"q": {slot: target}, "duration":
        s robot time}. They ramp from their present command and are then held at the target."""
        with self.lock:
            s = self.session
            if s is None or not s["thread"].is_alive():
                raise ReachError("INVALID_SIM_STATE", "no move_ee session")
            st = self.state(s["side"])
            if st is None:
                raise ReachError("INVALID_SIM_STATE", f"no fresh rt/lowstate from the {s['side']}")
            allowed = self.hold_slots_allowed()
            dur_ms = max(0.0, float(c.get("duration") or 0.0)) * 1000.0
            ramps = {}
            for k, v in (c.get("q") or {}).items():
                slot = int(k)
                if slot in RIGHT_SLOTS + LEFT_SLOTS:
                    raise ReachError("CONTROL_CONFLICT", f"motor {slot} is an arm joint: the arms are controlled by "
                                                         "move_ee (send a goal, or release_arms first)")
                if slot not in allowed or slot >= len(st["q_raw"]):
                    raise ReachError("INVALID_ARGUMENT", f"motor {slot} cannot be commanded during move_ee "
                                                         f"(possible: {allowed})")
                if not np.isfinite(float(v)):
                    raise ReachError("INVALID_ARGUMENT", f"motor {slot}: target not finite")
                cur = s["holds"].get(slot)
                q0 = float(cur[0]) if cur is not None else float(st["q_raw"][slot])
                ramps[slot] = {"q0": q0, "q1": float(v), "t0": None, "dur": dur_ms}
                if cur is None:  # a motor the session did not command so far: held where it is from now on
                    s["holds"][slot] = (q0, *EXTRA_HOLD_GAINS, 0.0)
            s["ramps"].update(ramps)
            return {"slots": sorted(ramps), "duration": dur_ms / 1000.0, "via": "move_ee session"}

    def holds_busy(self) -> bool:
        s = self.session
        return bool(s and s["thread"].is_alive() and s.get("ramps"))

    @staticmethod
    def _advance_ramps(s: dict, tick: float) -> None:
        """Hold targets along their ramps (robot time). Called every policy step with the session's lock held."""
        for slot, r in list(s["ramps"].items()):
            if r["t0"] is None:
                r["t0"] = tick
            a = 1.0 if r["dur"] <= 0.0 else min(1.0, max(0.0, (tick - r["t0"]) / r["dur"]))
            q, kp, kd, tau = s["holds"][slot]
            s["holds"][slot] = (r["q0"] + (r["q1"] - r["q0"]) * a, kp, kd, tau)
            if a >= 1.0:
                del s["ramps"][slot]

    def _limits_reached(self, st: dict, arms: list) -> list:
        """Arm joints of the given arms within LIMIT_MARGIN of a position limit: ["right_wrist_roll +1.887 (max +1.892)"]."""
        f = self.pol.cfg.raw.get("filter") or {}
        lo, hi = np.asarray(f.get("lo", []), float), np.asarray(f.get("hi", []), float)
        if len(lo) != 14 or len(hi) != 14:
            return []
        q = np.concatenate([st["q"][list(RIGHT_SLOTS)], st["q"][list(LEFT_SLOTS)]])
        out = []
        for a in arms:
            for k in range(7 * a, 7 * a + 7):
                if q[k] <= lo[k] + LIMIT_MARGIN:
                    out.append(f"{JOINT_NAMES[k]} {q[k]:+.3f} (min {lo[k]:+.3f})")
                elif q[k] >= hi[k] - LIMIT_MARGIN:
                    out.append(f"{JOINT_NAMES[k]} {q[k]:+.3f} (max {hi[k]:+.3f})")
        return out

    # ------------------------------------------------------------------ commands
    def goal(self, c: dict) -> dict:
        """New goal (starts the session if needed; a running goal is preempted)."""
        side = c.get("target") or "sim"
        if side == "real":
            raise ReachError("UNSUPPORTED_CAPABILITY", "move_ee on the real robot is not enabled yet (simulation only)")
        if side not in self.w.sides:
            raise ReachError("INVALID_SIM_STATE", "simulator not connected")
        goals = np.full((2, 7), np.nan)
        for a, key in enumerate(("right", "left")):
            g = c.get(key)
            if g is None or g == "hold":
                continue
            pos, quat = g.get("pos"), g.get("quat_xyzw")
            if pos is None or len(pos) != 3 or quat is None or len(quat) != 4:
                raise ReachError("INVALID_ARGUMENT", f"{key}: {{pos: [x, y, z], quat_xyzw: [qx, qy, qz, qw]}} or 'hold'")
            qn = float(np.linalg.norm(quat))
            if not np.isfinite(pos).all() or not (0.5 < qn < 1.5):
                raise ReachError("INVALID_ARGUMENT", f"{key}: position not finite or quaternion not normalised")
            goals[a, :3], goals[a, 3:] = pos, np.asarray(quat, float) / qn
        if np.isnan(goals).all() and not c.get("allow_hold_only"):
            raise ReachError("INVALID_ARGUMENT", "no goal: give right and / or left ({pos, quat_xyzw}); 'hold' keeps an arm")
        obstacles = np.asarray(c.get("obstacles") or [], float).reshape(-1, 11) if c.get("obstacles") else None
        busy = [n for n in ("joints", "arm_excite", "replay") if n in self.w.activities]
        if busy or self.w.mirror:
            raise ReachError("CONTROL_CONFLICT", f"the arms are commanded by {', '.join(busy) or 'mirroring'} of the "
                                                 "launcher: stop it first")
        with self.lock:
            pol = self._policy()
            st = self.state(side)
            if st is None:
                raise ReachError("INVALID_SIM_STATE", self.w.link_problem(side) or f"no fresh rt/lowstate from the {side}")
            bad = self._posture_problem(st)
            if bad:
                raise ReachError("INVALID_SIM_STATE", f"move_ee refused: body posture {bad} (lift / waist first)")
            old_offset = list(self.tcp_offset)
            if c.get("tcp_offset") is not None:
                self._set_tcp_offset(c.get("tcp_offset"))
            reach = self.reachability(st, goals, obstacles)
            inside = {k: v for k, v in reach.items() if v["verdict"] == "in_obstacle"}
            if inside and not c.get("allow_unreachable"):
                self._set_tcp_offset({"right": old_offset[0], "left": old_offset[1]})
                v = next(iter(inside.values()))
                raise ReachError("INVALID_ARGUMENT",
                                 f"move_ee refused, nothing moved: at the goal the arm / gripper would be "
                                 f"{v['goal_obstacle_clearance_m']:.3f} m from one of the obstacle boxes of this call, and "
                                 f"the safety layer keeps {v['obstacle_margin_m']:.3f} m: the arm would stop short of the goal. "
                                 "An obstacle box must not contain the place the gripper goes to: shrink / lower / move "
                                 "the box (e.g. only the rim or the wall that is in the way), raise the goal, or leave the "
                                 "obstacle out for the last approach.")
            bad = {k: v for k, v in reach.items() if v["verdict"] == "unreachable"}
            if bad and not c.get("allow_unreachable"):
                self._set_tcp_offset({"right": old_offset[0], "left": old_offset[1]})
                what = "; ".join(f"{k}: the nearest arm configuration the model finds is {v['pos_mm']:.0f} mm / "
                                 f"{v['rot_deg']:.0f} deg away from the goal"
                                 + (f" ({len(v['joints_at_limit'])} of 7 joints at their limits)" if v["joints_at_limit"] else "")
                                 for k, v in bad.items())
                raise ReachError("INVALID_ARGUMENT",
                                 f"move_ee refused, nothing moved: the goal is not reachable at the present body posture "
                                 f"(lift {st['lift'][0]:.3f} m, waist pitch {float(st['q'][14]):.3f} rad, waist yaw "
                                 f"{float(st['q'][12]):.3f} rad) - {what}. The arm reaches about 0.55 m from the shoulder "
                                 "(which moves with the lift and the waist) and cannot take every hand orientation "
                                 "everywhere: a goal far below / above the shoulder, across the body's centre line or "
                                 "pointing back at the robot is typical. Change the goal (position / approach direction), "
                                 "or the lift / waist / base first. A pose that becomes reachable only after the lift "
                                 "moves must be sent after the lift moved.")
            stall = c.get("stall_timeout")
            stall_ms = STALL_S * 1000.0 if stall is None else max(0.0, float(stall)) * 1000.0
            gid = f"ee-{next(_ids)}"
            g = {"id": gid, "status": "accepted", "target": side, "goals": goals, "obstacles": obstacles,
                 "timeout_ms": float(c.get("goal_timeout", 10.0)) * 1000.0, "tol_mm": float(c.get("tolerance_mm", 5.0)),
                 "tol_deg": float(c.get("tolerance_deg", 2.0)), "settle_ms": float(c.get("settle", 0.3)) * 1000.0,
                 "max_follow_error": float(c.get("max_follow_error", MAX_FOLLOW_ERROR)),
                 "trace": [] if c.get("trace") else None, "stall_ms": stall_ms, "best": None, "progress_tick": None,
                 "reach": reach,
                 "accepted_wall": time.time(), "start_tick": None, "ok_since": None, "feedback": {}, "result": None}
            prev = self.active
            if prev is not None and prev["status"] in ("accepted", "executing"):
                self._finish(prev, "preempted", f"preempted by {gid}")
            self.goals[gid] = g
            self.active = g
            for old in [k for k, v in self.goals.items() if v["result"] is not None][:-HISTORY]:
                self.goals.pop(old, None)
            if self.session is None or not self.session["thread"].is_alive() or self.session["side"] != side:
                self._start_session(side, st)
        return self.brief(g)

    def cancel(self, gid: Optional[str] = None) -> dict:
        with self.lock:
            g = self.active if gid in (None, "", "all") else self.goals.get(gid)
            if g is None:
                raise ReachError("NOT_FOUND", f"unknown goal {gid}")
            if g["status"] in ("accepted", "executing"):
                self._finish(g, "canceled", "canceled: the arms hold where they are")
            return self.brief(g)

    def release(self) -> dict:
        with self.lock:
            if self.active is not None and self.active["status"] in ("accepted", "executing"):
                self._finish(self.active, "canceled", "released")
            s = self.session
        if s is not None:
            s["stop"].set()
            s["thread"].join(timeout=2.0)
        return {"released": s is not None}

    def get(self, gid: Optional[str] = None) -> dict:
        with self.lock:
            g = self.active if gid in (None, "") else self.goals.get(gid)
            if g is None:
                raise ReachError("NOT_FOUND", f"unknown goal {gid}")
            return self.brief(g)

    def camera_views(self, side: str = "sim") -> dict:
        """The robot's cameras NOW, from the robot alone (launcher/camera_model.py): intrinsics and lens distortion of
        the calibration file, mounted on URDF links whose pose is the forward kinematics of the joint positions on
        rt/lowstate (lift, waist, arms). {image: [view + "pose_base"]}; nothing is asked from the simulator."""
        import torch

        from arm_reach.core.kinematics import UrdfKinematics
        from arm_reach.core.robot_spec import SPEC
        from launcher import camera_model as CM

        with self.lock:
            pol = self._policy()
            st = self.state(side)
            if st is None:
                raise ReachError("INVALID_SIM_STATE", self.w.link_problem(side) or f"no fresh rt/lowstate from the {side}")
            if getattr(self, "_cam_kin", None) is None:
                kin = UrdfKinematics(SPEC.urdf)
                self._cam_kin = (kin, CM.views(self.robot, self.ee or "dex1", SPEC.source_urdf, kin.links))
            kin, views = self._cam_kin
            if not views:
                raise ReachError("UNSUPPORTED_CAPABILITY", f"no camera description for the robot {self.robot!r} "
                                                           "(launcher/camera_model.py MOUNTS)")
            f32 = lambda x: torch.as_tensor(np.asarray(x, dtype=np.float32))  # noqa: E731
            mq = f32(st["q"]).reshape(-1)
            q = torch.stack([mq[list(s)] for s in (RIGHT_SLOTS, LEFT_SLOTS)])[None]
            qf = pol._q_full(q, mq, f32(st["lift"]).reshape(-1), f32(st["grippers"]).reshape(-1).clamp(0.0, 1.0))
            names = list(pol.geo.joint_names)
            qk = torch.zeros(1, len(kin.joint_names), dtype=torch.float64)
            for k, n in enumerate(kin.joint_names):
                if n in names:
                    qk[0, k] = float(qf[0, names.index(n)])
            links = sorted({v["mount"]["link"] for rows in views.values() for v in rows})
            fk = kin.forward(qk, links)
        out = {}
        for image, rows in views.items():
            res, x = [], 0
            for v in rows:
                p_l, R_l = (t[0].numpy().astype(float) for t in fk[v["mount"]["link"]])
                Rm = _quat_matrix(v["mount"]["quat_xyzw"])
                R = R_l @ Rm
                pos = p_l + R_l @ np.asarray(v["mount"]["pos"], float)
                res.append({"eye": v["eye"], "x_offset": x, "width": v["width"], "height": v["height"], "K": v["K"],
                            "distortion": v["distortion"], "calibration": v["calibration"], "mounted_on": v["mount"]["link"],
                            "pose_base": {"pos": [round(float(t), 5) for t in pos], "quat_xyzw": _matrix_quat(R)}})
                x += v["width"]
            out[image] = {"image_size": [x, res[0]["height"]],
                          "layout": "side by side: " + " | ".join(r["eye"] for r in res) if len(res) > 1 else "single view",
                          "views": res}
        return {"cameras": out, "tick_ms": st["tick"], "source": "camera calibration file + URDF kinematics of the joint "
                                                                 "positions on rt/lowstate (nothing from the simulator)"}

    def tcp_pose(self, side: str = "sim") -> dict:
        with self.lock:
            pol = self._policy()
            st = self.state(side)
            if st is None:
                raise ReachError("INVALID_SIM_STATE", self.w.link_problem(side) or f"no fresh rt/lowstate from the {side}")
            rows = pol.tcp_pose(st["q"], st["lift"], st["grippers"])
        return {"frame": "base", "right": {"pos": rows[0][:3], "quat_xyzw": rows[0][3:]},
                "left": {"pos": rows[1][:3], "quat_xyzw": rows[1][3:]}, "tick_ms": st["tick"],
                "lift": round(st["lift"][0], 4), "waist_pitch": round(float(st["q"][14]), 4),
                "waist_yaw": round(float(st["q"][12]), 4), "package": self.package, "tcp": self.tcp_info()}

    def brief(self, g: dict) -> dict:
        out = {k: g[k] for k in ("id", "status", "target", "feedback", "result")}
        out["goals"] = {key: None if np.isnan(g["goals"][a]).any() else
                        {"pos": [round(float(x), 4) for x in g["goals"][a, :3]],
                         "quat_xyzw": [round(float(x), 5) for x in g["goals"][a, 3:]]}
                        for a, key in enumerate(("right", "left"))}
        out["package"] = self.package
        out["tcp"] = self.tcp_info() if self.pol is not None else None
        out["reachability"] = g.get("reach") or None
        edge = [k for k, v in (g.get("reach") or {}).items() if v["verdict"] == "edge"]
        if edge:
            out["reachability_note"] = (f"{', '.join(edge)}: at the edge of the reach at this body posture (the model's "
                                        "goal configuration is off the goal): the arm may stop short of it")
        if g.get("trace") is not None:
            out["trace"] = g["trace"]
        out["session"] = (self.session or {}).get("info", {}).get("phase") if self.session else None
        return out

    # ------------------------------------------------------------------ execution
    def _finish(self, g: dict, status: str, message: str):
        g["status"] = status
        g["result"] = {"status": status, "message": message, "feedback": dict(g["feedback"])}
        if status != "succeeded":  # stop pursuing it: hold the arm where it is
            g["goals_active"] = False
        self.emit({"type": "event", "event": "reach_goal", "goal": {k: g[k] for k in ("id", "status", "result")}})

    def _start_session(self, side: str, st0: dict):
        stop = threading.Event()
        info = {"phase": "starting", "target": side, "package": self.package, "rtf": None}
        s = {"side": side, "stop": stop, "info": info, "holds": self._holds(st0), "ramps": {}}
        s["thread"] = threading.Thread(target=self._run, args=(s, st0), daemon=True, name="reach")
        self.session = s
        self.w.activities["reach"] = {"stop": stop, "info": info, "thread": s["thread"]}
        s["thread"].start()

    def _run(self, s: dict, st0: dict):
        emit = self.emit
        side_name, stop, info = s["side"], s["stop"], s["info"]
        side = self.w.sides[side_name]
        pol = self.pol
        pol.reset()
        dt_ms = float(pol.dt) * 1000.0
        lc0 = side.stats.get("rt/lowcmd", {}).get("count", 0)
        next_tick, last_tick, last_target = None, None, None
        hold_q = None  # stopped (cancel / abort): the measured arm joints, commanded without the policy
        hold_tau = None  # their gravity feed-forward
        need_reset = False
        ticks = []  # (wall, tick) of the last 2 s: real-time factor
        reason = None
        hold_goals = np.full((2, 7), np.nan)
        try:
            while not stop.is_set():
                if self.w.estop_seq != s.setdefault("estop0", self.w.estop_seq):
                    reason = "estop"
                    break
                st = self.state(side_name)
                if st is None:
                    lost = s.setdefault("lost_since", time.time())
                    if time.time() - lost > STALE_RESUME_S[side_name]:
                        reason = "stale"
                        break
                    if info.get("phase") != "paused: robot state lost":
                        info["phase"] = "paused: robot state lost"
                        info["interruptions"] = info.get("interruptions", 0) + 1
                        emit({"type": "event", "event": "reach_paused", "problem": self.w.link_problem(side_name)})
                    time.sleep(0.05)
                    continue
                if s.pop("lost_since", None) is not None:  # back: restart the motion state at the measured joints
                    pol.reset()
                    next_tick = last_tick = last_target = None
                    hold_q, need_reset = None, False
                    emit({"type": "event", "event": "reach_resumed"})
                if side.stats.get("rt/lowcmd", {}).get("count", 0) > lc0:
                    reason = "conflict"
                    break
                tick = st["tick"]
                if tick == last_tick:
                    time.sleep(0.002)
                    continue
                if last_tick is not None and tick < last_tick:  # simulator reset / restart
                    next_tick = None
                    pol.reset()
                last_tick = tick
                ticks.append((st["t"], tick))
                ticks = [x for x in ticks if st["t"] - x[0] <= 2.0]
                if len(ticks) > 2 and ticks[-1][0] - ticks[0][0] > 0.3:
                    info["rtf"] = round((ticks[-1][1] - ticks[0][1]) / 1000.0 / (ticks[-1][0] - ticks[0][0]), 3)
                if next_tick is None:
                    next_tick = tick
                if tick + 1e-6 < next_tick:
                    continue
                next_tick = (next_tick + dt_ms) if tick - next_tick < 5 * dt_ms else tick + dt_ms
                with self.lock:
                    g = self.active
                    pursuing = g is not None and g.get("goals_active", True) and g["status"] in ("accepted", "executing")
                    # reached: the policy keeps holding the goal; aborted / canceled: stop at once - the MEASURED
                    # joints are commanded (as g1d_deploy's controller stops: the policy's filtered command is ahead
                    # of the arm and would carry it on before coming back)
                    keep = pursuing or (g is not None and g["status"] == "succeeded")
                    goals = g["goals"] if keep else hold_goals
                    obstacles = g["obstacles"] if g else None
                    self._advance_ramps(s, tick)
                    holds = dict(s["holds"])
                # follow error (measured arm vs our last command): blocked / collided arm
                if last_target is not None:
                    q_arm = np.concatenate([st["q"][list(RIGHT_SLOTS)], st["q"][list(LEFT_SLOTS)]])
                    ferr = np.abs(q_arm - last_target)
                    k = int(np.argmax(ferr))
                    info["follow_error"] = round(float(ferr[k]), 3)
                    info["follow_joint"] = JOINT_NAMES[k]
                    if pursuing:
                        worst = g.setdefault("follow_worst", [0.0, None, 0])
                        if ferr[k] > worst[0]:
                            g["follow_worst"] = [round(float(ferr[k]), 3), JOINT_NAMES[k], tick - (g["start_tick"] or tick)]
                    if float(ferr[k]) > g["max_follow_error"] and pursuing:
                        with self.lock:
                            self._finish(g, "aborted", f"follow error {JOINT_NAMES[k]} {float(ferr[k]):.2f} rad > "
                                                       f"{g['max_follow_error']} (blocked / collision?): holding")
                        pol.reset()
                        continue
                bad = self._posture_problem(st)
                if bad and pursuing:
                    with self.lock:
                        self._finish(g, "aborted", f"body posture {bad}: holding")
                    continue
                if keep:
                    if need_reset:  # first goal after a stop: the command filter restarts at the measured joints
                        pol.reset()
                        need_reset = False
                    hold_q = None
                    target = pol.step(st["q"], st["dq"], st["lift"], st["grippers"], goals, obstacles).numpy()
                else:
                    if hold_q is None:
                        hold_q = np.concatenate([st["q"][list(RIGHT_SLOTS)], st["q"][list(LEFT_SLOTS)]])
                        hold_tau = self._hold_gravity(st)
                        need_reset = True
                    target = hold_q
                if g is not None and pursuing and g.get("trace") is not None and len(g["trace"]) < 3000:
                    q_arm = np.concatenate([st["q"][list(RIGHT_SLOTS)], st["q"][list(LEFT_SLOTS)]])
                    g["trace"].append([tick, round(time.time(), 3)] + [round(float(x), 4) for x in target] +
                                      [round(float(x), 4) for x in q_arm])
                self.w.publish(side_name, "rt/lowcmd", "LowCmd_",
                               self._lowcmd(target, holds, st, None if keep else hold_tau))
                last_target = target
                li = pol.last_info
                info["phase"] = "executing" if pursuing else ("holding goal" if keep else "stopped: holding measured pose")
                info["tick_ms"] = tick
                info["tcp_base"] = li.get("tcp_base")
                # how far the held arms are from their goals (a held goal can become unreachable when the body moves)
                info["goal_err"] = ({("right", "left")[a]: [round(li["pos_err_mm"][a], 1), round(li["rot_err_deg"][a], 1)]
                                     for a in range(2) if not np.isnan(g["goals"][a]).any()}
                                    if g is not None and keep and "pos_err_mm" in li else None)
                if g is None or not pursuing or "pos_err_mm" not in li:
                    # nothing to judge: no goal, a finished goal that is only held, or the policy was just reset (the
                    # step after a follow-error abort: its feedback is gone - reading it ended the session, 2026-11-27)
                    continue
                with self.lock:
                    if g["start_tick"] is None:
                        g["start_tick"] = tick
                    elapsed = tick - g["start_tick"]
                    arms = [a for a in range(2) if not np.isnan(g["goals"][a]).any()]
                    fb = {"elapsed_s": round(elapsed / 1000.0, 3), "robot_time_ms": tick, "rtf": info.get("rtf"),
                          "pos_err_mm": {("right", "left")[a]: round(li["pos_err_mm"][a], 2) for a in arms},
                          "rot_err_deg": {("right", "left")[a]: round(li["rot_err_deg"][a], 3) for a in arms},
                          "safety_layer_active": round(float(li.get("cbf_active", 0.0)), 4),
                          "min_obstacle_clearance_m": round(li["min_obstacle_clear"], 4),
                          "min_self_clearance_m": round(li["min_self_clear"], 4),
                          "min_arm_clearance_m": round(li["min_arm_clear"], 4),
                          "tcp_base": {"right": li["tcp_base"][0], "left": li["tcp_base"][1]},
                          "follow_error_max": g.get("follow_worst")}
                    if info.get("interruptions"):
                        fb["state_interruptions"] = info["interruptions"]
                    g["feedback"] = fb
                    if g["status"] == "accepted":
                        g["status"] = "executing"
                    ok = all(li["pos_err_mm"][a] <= g["tol_mm"] and li["rot_err_deg"][a] <= g["tol_deg"] for a in arms)
                    if ok:
                        g["ok_since"] = g["ok_since"] if g["ok_since"] is not None else tick
                        if tick - g["ok_since"] >= g["settle_ms"]:
                            g["status"] = "succeeded"
                            g["result"] = {"status": "succeeded", "message": "reached: holding", "feedback": fb}
                            emit({"type": "event", "event": "reach_goal",
                                  "goal": {k: g[k] for k in ("id", "status", "result")}})
                    else:
                        g["ok_since"] = None
                    # progress of the TCP error (per arm: position, orientation): a goal that stops getting closer
                    # is not reachable at this body posture - say so now instead of at the timeout
                    errs = [(li["pos_err_mm"][a], li["rot_err_deg"][a]) for a in arms]
                    if g["best"] is None:
                        g["best"], g["progress_tick"] = [list(e) for e in errs], tick
                    else:
                        for b, e in zip(g["best"], errs):
                            for k in range(2):
                                if e[k] < b[k] - STALL_PROGRESS[k]:
                                    b[k], g["progress_tick"] = e[k], tick
                    if (g["status"] == "executing" and g["stall_ms"] > 0 and elapsed >= STALL_MIN_S * 1000.0
                            and tick - g["progress_tick"] >= g["stall_ms"]):
                        names = [("right", "left")[a] for a in arms]
                        off = [f"{n} {e[0]:.1f} mm / {e[1]:.1f} deg" for n, e in zip(names, errs)
                               if e[0] > g["tol_mm"] or e[1] > g["tol_deg"]]
                        what = ("orientation" if all(e[0] <= g["tol_mm"] for e in errs) else
                                "position" if all(e[1] <= g["tol_deg"] for e in errs) else "pose")
                        limits = self._limits_reached(st, arms)
                        cause, why, advice = self._stall_cause(fb, limits, info.get("follow_error", 0.0),
                                                               info.get("follow_joint"),
                                                               obstacles is not None and len(obstacles) > 0)
                        fb["stalled"] = {"cause": cause, "unreached": what, "joints_at_limit": limits,
                                         "lift": round(st["lift"][0], 4), "waist_pitch": round(float(st["q"][14]), 4),
                                         "waist_yaw": round(float(st["q"][12]), 4),
                                         "safety_layer_active": fb["safety_layer_active"],
                                         "follow_error": info.get("follow_error")}
                        g["feedback"] = fb
                        self._finish(g, "aborted",
                                     f"stalled: no progress for {g['stall_ms'] / 1000.0:g} s at {', '.join(off) or 'the goal'} "
                                     f"(body: lift {st['lift'][0]:.3f} m, waist pitch {float(st['q'][14]):.3f} rad) - {why}. "
                                     f"{advice} Holding.")
                    if g["status"] == "executing" and elapsed > g["timeout_ms"]:
                        self._finish(g, "aborted", f"timeout after {g['timeout_ms'] / 1000.0:g} s robot time: holding")
        except Exception as e:  # noqa: BLE001
            reason = f"error: {e}"
            import traceback

            emit({"type": "error", "msg": f"move_ee: {e}", "trace": traceback.format_exc()[-800:]})
        finally:
            with self.lock:
                g = self.active
                if g is not None and g["status"] in ("accepted", "executing"):
                    self._finish(g, "aborted", {"stale": "robot state lost", "conflict":
                                                "another program publishes rt/lowcmd (teleoperation?)",
                                                "estop": "e-stop"}.get(reason, reason or "session ended"))
                info["phase"] = "ended" + (f" ({reason})" if reason else "")
                self.w.activities.pop("reach", None)
            emit({"type": "event", "event": "reach_session_end", "reason": reason})
            # the simulator keeps applying the last command by itself (its arms hold); a real session would ramp the
            # gains down here (arm_excite's release)
