# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""DDS worker: the launcher's only DDS process. Connects the simulator (domain 1) and, optionally, the real robot
(domain 0 on a given network interface) at the same time.

It runs as a child process of the launcher (launcher/dds_link.py) because a CycloneDDS domain cannot be re-created
in a running process (changing the robot / interface = restarting the worker). Protocol: one JSON object per line,
commands on stdin, events on stdout ({"type": "snapshot" | "event" | "error" | "ready", ...}).

Features: topic monitor (rates, latest values), recording of all topics of both sides (raw messages, lossless),
mirroring the real robot's commands into the simulator, replaying recorded real commands into the simulator while
recording its response, short base commands (real robot only with an explicit confirmation, speed caps, command
timeout on the robot side), e-stop, simulator reset and joint targets (simulator only).

Safety: the only joint commands (rt/lowcmd) the worker sends to the real robot are the arm excitation of the
calibration (``arm_excite``: G1-D / R1-A7-D / H2-D arms, an explicit confirmation per run, the enabling / watchdog /
release scheme of uni_calib's hand-eye calibration, see ``arm_excite``). When the launcher goes away (stdin closed) it
stops every command stream (the arms are held, then released gently), sends zero base commands and exits.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
import traceback

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cyclonedds.domain import Domain, DomainParticipant  # noqa: E402
from cyclonedds.pub import DataWriter  # noqa: E402
from cyclonedds.qos import Policy, Qos  # noqa: E402
from cyclonedds.sub import DataReader  # noqa: E402
from cyclonedds.topic import Topic  # noqa: E402

from launcher import dds_msgs as M  # noqa: E402
from launcher import robot_profiles as P  # noqa: E402

REAL_CAPS = {"lin": 0.5, "ang": 1.0, "lift": 1.0}  # hard limits of base commands to the real robot
MIN_RTF = 0.05  # slowest real-time factor of the simulator a robot-time command waits for (then: wall clock)
# arm excitation safety (real robot)
# measured vs commanded arm joint (collision / blocked arm) -> safe stop: per joint ARM_DEV_TORQUE / kp, i.e. about
# the same pushing force for every robot (H2-D kp 300 -> 0.08 rad, G1-D kp 80 -> 0.19 rad), within ARM_DEV_RANGE
ARM_DEV_TORQUE = (15.0, 15.0, 15.0, 15.0, 5.0, 5.0, 5.0)  # [N·m] shoulder x3, elbow, wrist x3 (the waist yaw: 15)
# the motors differ per robot: for the shoulder and elbow joints the pushing torque is at least ARM_DEV_PEAK_FRACTION
# of the joint's motor peak (URDF <limit effort>). H2-D shoulder pitch (130 N·m, kp 300): 32.5 N·m -> 0.108 rad; with
# 15 N·m (0.08 rad) its tracking at the 2 Hz chirp, where the arm resonates (1.5x the commanded amplitude), stopped
# every multi-joint run. G1-D (25 N·m motors) and R1-A7-D (60 / 33 N·m) keep ARM_DEV_TORQUE (25 % of their peaks is
# less). The wrists keep ARM_DEV_TORQUE: the H2-D wrist roll has a 60 N·m motor, 25 % of it would allow 0.375 rad
# (21 deg) against an obstacle, and its real tracking error stays below 0.07 rad
ARM_DEV_PEAK_FRACTION = 0.25
ARM_DEV_PEAK_JOINTS = (0, 1, 2, 3)  # per arm: shoulder x3, elbow (the waist joints after both arms: also)
ARM_DEV_RANGE = (0.08, 0.40)  # [rad]
# during a chirp the arm may resonate (real H2-D shoulder pitch at 2.6-3 Hz: 1.8x the commanded amplitude, 0.11 rad
# off the command): there the protection is the joint range (URDF limits minus ARM_LIMIT_MARGIN, always checked) and a
# coarse collision stop at ARM_DEV_RANGE[1]; the other segments keep the per-joint deviation limit
ARM_LIMIT_MARGIN = 0.05  # [rad]
# while the command moves fast (chirp, steps) the joint lags behind it: the allowed deviation grows by how much the
# command changed during the last ARM_DEV_LAG (real H2-D shoulder at a 2 Hz chirp: 0.078 rad of pure tracking lag,
# while the static limit is 0.08); holds / slow moves keep the static limit
ARM_DEV_LAG = 0.1  # [s]
ARM_MAX_DQ = 4.0  # [rad/s] measured arm joint speed -> safe stop
ARM_STALE_REAL = 0.3  # [s] without real rt/lowstate -> released at once (the arm cannot be watched any more)
ARM_STALE_SIM = 3.0  # [s] without simulator rt/lowstate -> the simulator part stops
ARM_ENABLE_S = 1.0  # [s] gain ramp-in on the real robot (holding the measured pose)
ARM_HOLD_S = 1.0  # [s] hold where the arm is after a stop
ARM_RELEASE_S = 1.0  # [s] gains / feed-forward ramped down to 0 at the end (then all motors disabled)


class CodedError(RuntimeError):
    """Error with a code of launcher/errors.py (INVALID_ARGUMENT, CONTROL_CONFLICT, ...)."""

    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
_out_lock = threading.Lock()


def emit(obj: dict):
    line = json.dumps(obj, ensure_ascii=False, separators=(",", ":"), default=float)
    with _out_lock:
        sys.stdout.write(line + "\n")
        sys.stdout.flush()


def _xml(domain: int, iface: str | None) -> str:
    nic = (f'<NetworkInterface name="{iface}" priority="default" multicast="default"/>' if iface
           else '<NetworkInterface autodetermine="true" priority="default" multicast="default"/>')
    return (f'<?xml version="1.0" encoding="UTF-8" ?><CycloneDDS><Domain Id="{domain}"><General><Interfaces>{nic}'
            '</Interfaces></General></Domain></CycloneDDS>')


WRITER_WINDOW = 2.0  # [s] a command writer of another program counts while it sent a sample within this time


class Side:
    """One DDS domain (sim or real) with readers on all topics of the robot."""

    def __init__(self, name: str, domain: int, iface: str | None, topics: list):
        self.name, self.domain, self.iface = name, domain, iface
        self._domain = Domain(domain, _xml(domain, iface))
        self.dp = DomainParticipant(domain)
        self.topics = {}  # topic -> dict(type, kind, reader, topic)
        self.writers = {}
        self.stats = {}
        self.last = {}  # topic -> (time, extracted)
        self.tasks_seen = {}  # rt/sim_state task name -> last time
        self.raw = {}  # topic -> latest String_ payload (rt/sim_state, rt/rewards_state)
        # writers of other programs, from the samples themselves: topic -> {publication handle: last sample time}.
        # (Not from the built-in DCPSPublication topic: cyclonedds-python segfaults decoding some publications seen on
        # the real robot's network.) The readers ignore this process's own writers, so every sample is foreign.
        self._writers_seen = {}
        self._pub_lock = threading.Lock()
        ignore_own = Qos(Policy.IgnoreLocal.Participant)
        for topic, type_name, kind in topics:
            if topic in self.topics:
                continue
            t = Topic(self.dp, topic, M.TYPES[type_name])
            self.topics[topic] = {"type": type_name, "kind": kind, "topic": t,
                                  "reader": DataReader(self.dp, t, qos=ignore_own)}
            self.stats[topic] = {"count": 0, "last": 0.0, "hz": 0.0, "_win": []}

    def note_writers(self, topic: str, samples, now: float):
        """Remember the writers (publication handles) of received command samples."""
        with self._pub_lock:
            seen = self._writers_seen.setdefault(topic, {})
            for s in samples:
                try:
                    seen[s.sample_info.publication_handle] = now
                except AttributeError:
                    seen[0] = now

    def external_writers(self) -> dict:
        """topic -> number of writers of other programs (e.g. a teleoperation client publishing rt/lowcmd) that sent
        a sample within WRITER_WINDOW seconds (a writer that exists but sends nothing is not counted)."""
        now = time.time()
        out = {}
        with self._pub_lock:
            for topic, seen in self._writers_seen.items():
                for h in [h for h, t in seen.items() if now - t > WRITER_WINDOW]:
                    del seen[h]
                if seen:
                    out[topic] = len(seen)
        return out

    def writer(self, topic: str, type_name: str) -> DataWriter:
        w = self.writers.get(topic)
        if w is None:
            info = self.topics.get(topic)
            t = info["topic"] if info else Topic(self.dp, topic, M.TYPES[type_name])
            w = self.writers[topic] = DataWriter(self.dp, t)
        return w

    def write(self, topic: str, type_name: str, msg):
        self.writer(topic, type_name).write(msg)


class Worker:
    def __init__(self, a):
        self.robot, self.ee, self.gear = a.robot, (a.ee or None), a.gear
        self.lock = threading.RLock()
        self.sides = {}
        topics = P.robot_topics(self.robot, self.ee)
        self.sides["sim"] = Side("sim", a.sim_domain, a.sim_iface or None, topics + P.SIM_ONLY_TOPICS
                                 + [("rt/reset_pose/cmd", "String_", "cmd")])
        if a.real_iface:
            self.sides["real"] = Side("real", a.real_domain, a.real_iface, topics)
        self.recording = None  # dict(dir, files, start, counts, max_hz, next)
        self.mirror = False
        self.mirror_count = 0
        self.activities = {}  # name -> dict(stop=Event, thread, info)
        self.commanded = set()  # sides that received base commands (zeroed on e-stop)
        # e-stop counter: a command received before an e-stop starts nothing after it (e.g. an arm excitation still
        # planning when the e-stop is pressed). The handling thread remembers the counter at the command's arrival.
        self.estop_seq = 0
        self._cmd_ctx = threading.local()
        self.running = True
        from launcher.reach_exec import ReachExecutor

        self.reach = ReachExecutor(self, emit)  # move_ee (two-arm reach policy over rt/lowcmd)

    # ------------------------------------------------------------------ receive loop
    def poll_loop(self):
        while self.running:
            got = False
            for side in self.sides.values():
                for topic, info in side.topics.items():
                    try:
                        samples = info["reader"].take(N=64)
                    except Exception:
                        continue
                    # a writer that went away delivers InvalidSample (dispose / unregister): no data
                    samples = [s for s in samples if type(s).__name__ != "InvalidSample"]
                    if not samples:
                        continue
                    got = True
                    now = time.time()
                    st = side.stats[topic]
                    st["count"] += len(samples)
                    st["last"] = now
                    st["_win"].append((now, len(samples)))
                    msg = samples[-1]
                    try:
                        side.last[topic] = (now, M.extract(info["type"], msg))
                    except Exception:
                        pass
                    if topic in ("rt/sim_state", "rt/rewards_state"):
                        side.raw[topic] = (now, msg.data)
                    if topic == "rt/sim_state":  # several simulators on the domain mix their topics
                        for smp in samples:
                            task = M.extract("String_", smp).get("task")
                            if task:
                                side.tasks_seen[task] = now
                    if info["kind"] == "cmd":
                        side.note_writers(topic, samples, now)
                    if self.recording is not None:
                        self._record(side.name, topic, samples, now)
                    if self.mirror and side.name == "real" and info["kind"] == "cmd" and "sim" in self.sides:
                        for s in samples:
                            try:
                                self.publish("sim", topic, info["type"], s)
                                self.mirror_count += 1
                            except Exception as e:
                                emit({"type": "error", "msg": f"镜像 {topic} 失败: {e}"})
            if not got:
                time.sleep(0.001)

    def _record(self, side: str, topic: str, samples, now: float):
        rec = self.recording
        key = (side, topic)
        with self.lock:
            if rec is None or key not in rec["files"]:
                return
            f = rec["files"][key]
            max_hz = rec["max_hz"] if self.sides[side].topics[topic]["kind"] == "state" else 0
            for s in samples:
                if max_hz and now < rec["next"].get(key, 0.0):
                    continue
                rec["next"][key] = now + (1.0 / max_hz if max_hz else 0.0)
                try:
                    M.write_record(f, rec["tmap"](now) if rec["tmap"] else now, s.serialize())
                    rec["counts"][key] = rec["counts"].get(key, 0) + 1
                except Exception:
                    pass

    def publish(self, side: str, topic: str, type_name: str, msg):
        """Write a message and record it (our own readers ignore our writes: IgnoreLocal)."""
        self.sides[side].write(topic, type_name, msg)
        if self.recording is not None and (side, topic) in self.recording["files"]:
            self._record(side, topic, [msg], time.time())

    # ------------------------------------------------------------------ link diagnostics
    def link_problem(self, side_name: str) -> str | None:
        """Why no robot state arrives on a side (None: it does, or unknown): the usual cause is the network -
        DDS sockets are bound to an interface address when they are created; when that address goes away (cable
        pulled, address changed, Wi-Fi roamed) they stay dead until the programs restart."""
        side = self.sides.get(side_name)
        if side is None:
            return None
        ls = side.last.get("rt/lowstate")
        age = None if not ls else time.time() - ls[0]
        if age is not None and age < 3.0:
            return None
        what = "仿真" if side_name == "sim" else "真机"
        msg = f"没有收到{what}的 rt/lowstate" + (f"（已中断 {age:.0f} s）" if age is not None else "")
        try:
            import socket

            import psutil

            have = {a.address for addrs in psutil.net_if_addrs().values() for a in addrs if a.family == socket.AF_INET}
            bound = {c.laddr.ip for c in psutil.Process().net_connections(kind="udp4") if c.laddr and c.laddr.ip}
            gone = sorted(ip for ip in bound if ip not in have and ip != "0.0.0.0")
            if gone:
                return (msg + f"：本进程的 DDS 套接字绑定在 {', '.join(gone)}，这个地址已不在本机任何网卡上（网线被拔 / "
                        f"网卡地址被修改 / Wi-Fi 切换）。DDS 不会自行恢复：请重启{what}侧程序（仿真：重新启动仿真）；"
                        "本机仿真可在启动选项里设 dds_iface=lo，使其不依赖物理网卡")
        except Exception:  # noqa: BLE001 - diagnostics only
            pass
        return msg + ("（仿真是否在运行？是否与仿真使用同一个 DDS 网卡？）" if side_name == "sim" else "")

    # ------------------------------------------------------------------ snapshot
    def snapshot(self) -> dict:
        now = time.time()
        out = {"type": "snapshot", "time": now, "robot": self.robot, "end_effector": self.ee, "sides": {}}
        for side in self.sides.values():
            topics = {}
            for topic, st in side.stats.items():
                win = [w for w in st["_win"] if now - w[0] < 2.0]
                st["_win"] = win
                st["hz"] = sum(n for _, n in win) / 2.0 if win else 0.0
                topics[topic] = {"hz": round(st["hz"], 1), "age": round(now - st["last"], 2) if st["last"] else None,
                                 "count": st["count"], "kind": side.topics[topic]["kind"]}
            ext = side.external_writers()
            for topic, info in topics.items():
                info["writers"] = ext.get(topic, 0)
            data = {"topics": topics, "domain": side.domain, "iface": side.iface}
            problem = self.link_problem(side.name)
            if problem:
                data["problem"] = problem
            ls = side.last.get("rt/lowstate")
            if ls and now - ls[0] < 2.0:
                data["lowstate"] = {"q": [round(x, 4) for x in ls[1]["q"]], "dq": [round(x, 3) for x in ls[1]["dq"]],
                                    "tau": [round(x, 2) for x in ls[1]["tau"]]}
            lc = side.last.get("rt/lowcmd")
            if lc and now - lc[0] < 2.0:
                data["lowcmd"] = {"q": [round(x, 4) for x in lc[1]["q"]], "mode": lc[1]["mode"]}
            if P.get_robot(self.robot).get("base"):
                base, cmd = {}, {}
                for topic, (t, ex) in side.last.items():
                    if now - t > 2.0:
                        continue
                    base.update(P.base_state_values(self.robot, self.gear, topic, ex))
                    cmd.update(P.base_cmd_values(self.robot, self.gear, topic, ex))
                data["base"] = {k: round(v, 4) for k, v in base.items()}
                data["base_cmd"] = {k: round(v, 4) for k, v in cmd.items()}
            hands = {}
            for topic, (t, ex) in side.last.items():
                if now - t < 2.0 and side.topics[topic]["kind"] == "state" and topic.split("/")[1] in (
                        "dex1", "dex3", "inspire", "linkerhand"):
                    hands[topic] = [round(x, 3) for x in ex.get("q", [])]
            data["hands"] = hands
            ss = side.last.get("rt/sim_state")
            if ss and now - ss[0] < 3.0:
                data["task"] = ss[1].get("task")
            data["tasks"] = sorted(t for t, ts in side.tasks_seen.items() if now - ts < 3.0)
            out["sides"][side.name] = data
        rec = self.recording
        out["recording"] = ({"dir": rec["dir"], "elapsed": round(now - rec["start"], 1),
                             "samples": sum(rec["counts"].values())} if rec else None)
        out["mirror"] = {"on": self.mirror, "count": self.mirror_count}
        out["activities"] = {k: v["info"] for k, v in self.activities.items()}
        return out

    # ------------------------------------------------------------------ recording
    def record_start(self, c):
        with self.lock:
            if self.recording is not None:
                raise RuntimeError("已在录制")
            d = c["dir"]
            os.makedirs(d, exist_ok=True)
            files = {}
            sides = c.get("sides") or list(self.sides)
            kinds = c.get("kinds") or ["cmd", "state"]
            for sname in sides:
                side = self.sides.get(sname)
                if side is None:
                    continue
                for topic, tinfo in side.topics.items():
                    if topic in ("rt/sim_state", "rt/rewards_state", "rt/reset_pose/cmd") or tinfo["kind"] not in kinds:
                        continue
                    files[(sname, topic)] = open(os.path.join(d, M.rec_filename(sname, topic)), "wb")
            self.recording = {"dir": d, "files": files, "start": time.time(), "counts": {}, "next": {},
                              "max_hz": float(c.get("max_hz") or 0), "tmap": c.get("tmap"),
                              "purpose": c.get("purpose", "record")}
        emit({"type": "event", "event": "record_started", "dir": d, "purpose": self.recording["purpose"]})

    def record_stop(self, c=None):
        with self.lock:
            rec, self.recording = self.recording, None
        if rec is None:
            return
        for f in rec["files"].values():
            f.close()
        for key, f in rec["files"].items():  # drop empty topic files
            if not rec["counts"].get(key):
                try:
                    os.remove(f.name)
                except OSError:
                    pass
        counts = {f"{s}:{t}": n for (s, t), n in rec["counts"].items()}
        emit({"type": "event", "event": "record_stopped", "dir": rec["dir"], "start": rec["start"], "end": time.time(),
              "counts": counts, "purpose": rec["purpose"]})

    # ------------------------------------------------------------------ activities (command streams)
    def _start_activity(self, name: str, fn, info: dict):
        old = self.activities.get(name)
        if old and old["thread"].is_alive():
            raise RuntimeError(f"{name} 正在进行")
        if name in ("joints", "arm_excite", "replay") and "reach" in self.activities:
            raise CodedError("CONTROL_CONFLICT", "move_ee 正在控制手臂：先 release_arms / cancel")
        seq0 = getattr(self._cmd_ctx, "estop_seq", self.estop_seq)
        if self.estop_seq != seq0:
            raise RuntimeError("已急停：命令未执行")
        stop = threading.Event()
        act = {"stop": stop, "info": dict(info)}

        def run():
            try:
                fn(stop, act["info"])
                emit({"type": "event", "event": f"{name}_done", "info": act["info"], "stopped": stop.is_set()})
            except Exception as e:
                emit({"type": "error", "msg": f"{name} 失败: {e}", "trace": traceback.format_exc()[-800:]})
                emit({"type": "event", "event": f"{name}_done", "info": act["info"], "error": str(e)})
            finally:
                self.activities.pop(name, None)

        act["thread"] = threading.Thread(target=run, daemon=True, name=name)
        self.activities[name] = act
        if self.estop_seq != seq0:  # an e-stop between the check above and the registration
            act["info"]["estop"] = True
            stop.set()
        act["thread"].start()

    def _targets(self, c) -> list:
        targets = c.get("targets") or [c.get("target") or "sim"]
        for t in targets:
            if t not in self.sides:
                raise RuntimeError(f"未连接: {'真机' if t == 'real' else '仿真'}")
            if t == "real" and not c.get("confirm_real"):
                raise RuntimeError("向真机发送命令需要确认（confirm_real）")
        return targets

    def _check_conflict(self, side: str, topics, force: bool = False):
        """CONTROL_CONFLICT if another program (teleoperation, keyboard tool, ...) writes one of the topics."""
        if force or side not in self.sides:
            return
        ext = self.sides[side].external_writers()
        busy = [t for t in topics if ext.get(t)]
        if busy:
            raise CodedError("CONTROL_CONFLICT", f"{'真机' if side == 'real' else '仿真'}的 {', '.join(busy)} 正被其它程序发布"
                                                 "（遥操作 / 键盘工具？）；先停止它，或用 force 强制")

    def _base_topics(self) -> list:
        b = P.get_robot(self.robot)["base"]
        return sorted({b["cmd_topic"], b["lift_cmd_topic"]})

    def _send_base(self, targets, lin, ang, lift):
        for t in targets:
            l, a, z = lin, ang, lift
            if t == "real":
                l = max(-REAL_CAPS["lin"], min(REAL_CAPS["lin"], l))
                a = max(-REAL_CAPS["ang"], min(REAL_CAPS["ang"], a))
                z = max(-REAL_CAPS["lift"], min(REAL_CAPS["lift"], z))
            for topic, ty, kw in P.base_cmd_messages(self.robot, self.gear, l, a, z):
                msg = M.twist(**kw) if ty == "Twist_" else M.point32(**kw)
                self.publish(t, topic, ty, msg)
            self.commanded.add(t)

    def base_sequence(self, c):
        """segments [[duration, lin, ang, lift], ...] published at ``rate`` Hz to the targets (the ``base`` command)."""
        if not P.get_robot(self.robot).get("base"):
            raise RuntimeError("该机器人没有移动底盘")
        targets = self._targets(c)
        for t in targets:
            self._check_conflict(t, self._base_topics(), bool(c.get("force")))
        segs = [(float(d), float(l), float(a), float(z)) for d, l, a, z in c["segments"]]
        rate = float(c.get("rate") or 50.0)
        total = sum(s[0] for s in segs)
        name = c.get("name") or "base"
        # robot_time: the durations are the ROBOT's time (rt/lowstate tick; the simulator publishes its simulated time
        # there and may run slower than real time), so "0.2 m/s for 2 s" moves 0.4 m in the simulator as on the robot.
        # Simulator only (the real robot's clock is the wall clock); without a tick the wall clock is used.
        clock = self._sim_clock if c.get("robot_time") and targets == ["sim"] else None

        def fn(stop, info):
            t0, w0 = (clock() if clock else None), time.time()
            if t0 is None:
                now = time.time
            else:
                info["time_base"] = "robot"
                wall_limit = w0 + total / MIN_RTF + 5.0  # a stopped / very slow simulator must not hold the command

                def now():
                    t = clock()
                    return w0 + (t - t0) if t is not None and time.time() < wall_limit else w0 + total + 1.0
            for i, (dur, l, a, z) in enumerate(segs):
                seg_end = w0 + sum(s[0] for s in segs[:i + 1])
                while now() < seg_end and not stop.is_set():
                    self._send_base(targets, l, a, z)
                    info["elapsed"] = round(now() - w0, 2)
                    info["segment"] = i
                    time.sleep(1.0 / rate)
                if stop.is_set():
                    break
            for _ in range(10):  # end with zero commands
                self._send_base(targets, 0.0, 0.0, 0.0)
                time.sleep(1.0 / rate)

        self._start_activity(name, fn, {"targets": targets, "total": round(total, 2), "elapsed": 0.0, "segment": 0})

    def _sim_clock(self):
        """The simulator's time [s] (rt/lowstate tick, ms), None when no fresh state."""
        ls = self.sides["sim"].last.get("rt/lowstate") if "sim" in self.sides else None
        if not ls or time.time() - ls[0] > 2.0:
            return None
        return float(ls[1].get("tick", 0)) / 1000.0

    def estop(self, c=None):
        self.estop_seq += 1  # first: commands still being prepared start nothing (_start_activity)
        for act in list(self.activities.values()):
            act["info"]["estop"] = True  # the arm excitation then holds where it is and releases (no move back)
            act["info"]["phase"] = "急停：原地保持"  # shown at once (the run thread updates it from here)
            act["stop"].set()
        self.mirror = False
        targets = [t for t in self.commanded if t in self.sides]  # never interfere with other senders
        emit({"type": "event", "event": "estop_set", "targets": targets, "activities": list(self.activities)})
        if targets and P.get_robot(self.robot).get("base"):
            for _ in range(25):  # 0.5 s of zero base / lift commands
                try:
                    self._send_base(targets, 0.0, 0.0, 0.0)
                except Exception:
                    pass
                time.sleep(0.02)
        emit({"type": "event", "event": "estop", "targets": targets})

    # ------------------------------------------------------------------ arm excitation (calibration)
    def arm_excite(self, c):
        """The same arm excitation plan (launcher/arm_excite.py) to the simulator and / or the real robot, recorded.

        Real robot (like uni_calib's hand-eye calibration ArmHold and unirobot's low-level driver): rt/lowcmd unitree_hg
        at 250 Hz, mode_pr 0, mode_machine of rt/lowstate, only the arm motors (and waist / head held at their measured
        position) enabled, unirobot's gains, gravity feed-forward of the commanded pose. Before: rt/lowstate fresh, no
        other rt/lowcmd writer, joint readings within the limits. Enabling: gains ramped in over ARM_ENABLE_S holding
        the measured pose. Watchdogs: stale rt/lowstate (released at once), deviation / speed / another rt/lowcmd writer
        / stop / e-stop (held where the arm is, then - for a stop - back to the start pose, then released gently). End:
        gains and feed-forward ramped to 0, then every motor disabled (mode 0) - the arms hang as before.
        Simulator: the same plan along the simulated time (rt/lowstate tick, the simulator may be slower than real time).
        ``dry_run``: the real part runs completely but publishes nothing."""
        from launcher import arm_excite as AE

        if self.robot not in AE.ROBOTS:
            raise RuntimeError("手臂激励只支持 G1-D / R1-A7-D / H2-D")
        targets = self._targets(c)
        dry = bool(c.get("dry_run"))
        scale = float(c.get("scale") or 0.5)
        joints = c.get("joints")
        now = time.time()
        starts, lifts = {}, {}
        try:  # the selected end effector's model (hand masses / meshes)
            ee = AE.end_effector(self.robot, self.ee)
        except ValueError as e:
            raise RuntimeError(str(e))
        tree = AE.tree(self.robot, ee)
        mot = AE.motors(self.robot)
        for t in targets:
            name = "真机" if t == "real" else "仿真"
            side = self.sides[t]
            ls = side.last.get("rt/lowstate")
            if not ls or now - ls[0] > (ARM_STALE_REAL if t == "real" else 1.0):
                raise RuntimeError(f"没有收到{name}的 rt/lowstate" + ("（仿真是否在运行？）" if t == "sim" else ""))
            self._check_conflict(t, ["rt/lowcmd"], False)
            st = side.stats.get("rt/lowcmd")
            if st and st["last"] and now - st["last"] < 1.0:
                raise CodedError("CONTROL_CONFLICT", f"{name}的 rt/lowcmd 正被其它程序发布（unirobot / 遥操作 / 键盘工具？），"
                                                     "为避免冲突不启动；先关闭它")
            q = ls[1]["q"]
            if len(q) <= max(mot["slots"]):
                raise RuntimeError(f"{name}的 rt/lowstate 电机数不足")
            starts[t] = np.array([q[i] for i in mot["slots"]], float)
            # only the joints that move are checked: the arms and the selected non-arm options (head / waist). The
            # others are held where they are (e.g. the real H2-D head looks up to -0.58 rad, beyond the URDF's -0.52)
            moved = set(AE.ARM_JOINTS) | {mot["names"][mot["extra"][k]] for k in (joints or []) if int(k) in mot["extra"]}
            bad = [f"{n} = {v:+.3f}（限位 {tree.limits(n)[0]:+.3f} … {tree.limits(n)[1]:+.3f}）" for n, v in zip(mot["names"], starts[t])
                   if n in moved and not (tree.limits(n)[0] - 0.05 <= v <= tree.limits(n)[1] + 0.05)]
            if bad and t == "real":
                raise RuntimeError(f"真机关节读数超出 URDF 限位：{'；'.join(bad)}（电机编号 / 零位不对？头部 / 腰部可先转回限位内，"
                                   "或不勾选该关节）")
            lifts[t] = self._lift_height(t)
        cfg = AE.ROBOTS[self.robot]
        gains = (mot["kp"], mot["kd"])
        # the command is answered at once (the launcher waits only a few seconds); planning (seconds at large
        # amplitudes: the collision check narrows the ranges) runs inside the activity, where stop / e-stop work
        info = {"targets": targets, "dry_run": dry, "total": None, "elapsed": 0.0, "phase": "规划动作（碰撞检查）",
                "segment": "", "excite": None, "scale": scale}
        shared = {"real_abort": None}

        def fn(stop, info):
            try:  # the collision check runs at each side's measured lift height
                ramp = max(AE.make_plan(self.robot, starts[t], scale, joints, lift=lifts[t], ee=ee)["ramp"] for t in targets)
                plans = {t: AE.make_plan(self.robot, starts[t], scale, joints, t_ramp=ramp, lift=lifts[t], ee=ee) for t in targets}
            except AE.CollisionError as e:
                raise RuntimeError(f"{e}（升降高度：" + "，".join(f"{'真机' if t == 'real' else '仿真'} {lifts[t]} m" for t in targets) + "）")
            p0 = plans[targets[0]]
            info.update(total=p0["duration"], excite=p0["excite"], scale=p0["scale"], joints=p0["joints"])
            if stop.is_set():
                info["phase"] = "已停止（未开始）"
                info["result"] = {t: "estop" if info.get("estop") else "stop" for t in targets}
                return
            info["phase"] = "计算重力前馈"
            ffs = {t: AE.ff_table(self.robot, plans[t]["q"], plans[t]["fixed"], ee=ee, stop=stop) for t in targets}
            if stop.is_set():  # stopped / e-stopped before anything was sent
                info["phase"] = "已停止（未开始）"
                info["result"] = {t: "estop" if info.get("estop") else "stop" for t in targets}
                return
            rec = self.recording
            if rec is not None:
                for t in targets:
                    np.savez_compressed(os.path.join(rec["dir"], f"arm_plan_{t}.npz"), q=plans[t]["q"], ff=ffs[t])
            results = {}
            threads = [threading.Thread(target=self._arm_run, daemon=True, name=f"arm_{t}",
                                        args=(t, plans[t], ffs[t], gains, cfg, dry, stop, info, shared, results))
                       for t in targets]
            for th in threads:
                th.start()
            for th in threads:
                th.join()
            info["result"] = {t: r["reason"] for t, r in results.items()}
            if rec is not None:
                meta = {"robot": self.robot, "end_effector": ee, "rate": AE.RATE, "scale": p0["scale"], "joints": p0["joints"], "ranges": p0["ranges"],
                        "names": mot["names"], "slots": mot["slots"], "lift": {t: lifts[t] for t in targets},
                        "ramp": ramp, "excite": p0["excite"], "segments": p0["segments"], "kp": gains[0].tolist(),
                        "kd": gains[1].tolist(), "hold": {str(k): v for k, v in AE.hold_slots(self.robot).items()}, "dry_run": dry,
                        "option_joints": {str(o["index"]): o["joints"] for o in AE.joint_options(self.robot) if o["index"] is not None},
                        "sides": {t: {**results[t], "start": plans[t]["start"], "duration": plans[t]["duration"],
                                      "fixed": plans[t]["fixed"]} for t in targets}}
                with open(os.path.join(rec["dir"], "arm_excite.json"), "w") as f:
                    json.dump(meta, f, ensure_ascii=False, indent=1)

        self._start_activity("arm_excite", fn, info)

    def _lift_height(self, side: str):
        """Measured lift height [m] of a side (its lift state topic), None when not received (preview height)."""
        b = P.get_robot(self.robot).get("base") or {}
        last = self.sides[side].last.get(b.get("lift_state_topic"))
        if not last or time.time() - last[0] > 2.0:
            return None
        h = P.base_state_values(self.robot, self.gear, b["lift_state_topic"], last[1]).get("height")
        return None if h is None else round(float(h), 3)

    def _arm_run(self, t, plan, ff, gains, cfg, dry, stop, info, shared, results):
        """One side of the arm excitation (see arm_excite)."""
        from launcher import arm_excite as AE

        side, real = self.sides[t], t == "real"
        publish = not (real and dry)
        kp, kd = gains
        mot = AE.motors(self.robot)
        slots, names, dim = mot["slots"], mot["names"], len(mot["slots"])
        dev_torque = np.array(list(ARM_DEV_TORQUE) * 2 + [15.0] * (dim - 14))
        peak = AE.motor_peaks(self.robot, names, plan.get("end_effector"))
        by_peak = np.array([k % 7 in ARM_DEV_PEAK_JOINTS if k < 14 else True for k in range(dim)])
        dev_torque = np.where(by_peak, np.maximum(dev_torque, np.nan_to_num(ARM_DEV_PEAK_FRACTION * peak)), dev_torque)
        dev_lim = np.clip(dev_torque / np.maximum(kp, 1e-6), *ARM_DEV_RANGE)
        fixed = plan["fixed"]
        meas = lambda ls, key="q": np.asarray([ls[1][key][i] for i in slots], float)  # noqa: E731
        q_plan, n = plan["q"], len(plan["q"])
        q_start = np.asarray(plan["start"], float)
        ls0 = side.last["rt/lowstate"]
        hold = {int(i): (float(ls0[1]["q"][i]), g[0], g[1]) for i, g in AE.hold_slots(self.robot).items() if int(i) < len(ls0[1]["q"])}
        lc0 = side.stats.get("rt/lowcmd", {}).get("count", 0)
        period = 1.0 / (AE.RATE if real else 100.0)
        stale = ARM_STALE_REAL if real else ARM_STALE_SIM
        res = {"reason": None, "dry_run": dry if real else False, "t_enable": time.time()}
        results[t] = res
        last = {"q": q_start.copy(), "tau": ff[0].copy(), "s": 0.0 if real else 1.0}
        clock = {"next": time.time()}

        def pace():  # fixed rate by deadline (the loop's own time does not add to the period)
            clock["next"] += period
            dt = clock["next"] - time.time()
            if dt > 0:
                time.sleep(dt)
            elif dt < -0.1:  # far behind (e.g. a stall): restart the schedule
                clock["next"] = time.time()

        def send(q14, tau14, s, ls):
            mm = ls[1].get("mode_machine", 0) if ls else 0
            q_now = ls[1]["q"] if ls else []
            motors = {slots[k]: (q14[k], kp[k] * s, kd[k] * s, tau14[k] * s) for k in range(dim)}
            for i, (q, a, b) in hold.items():
                motors[i] = (q, a * s, b * s, 0.0)
            if publish:
                self.publish(t, "rt/lowcmd", "LowCmd_", M.lowcmd_motors(q_now, motors, mm))
            last.update(q=np.array(q14, float), tau=np.array(tau14, float), s=s)

        def fresh():
            ls = side.last.get("rt/lowstate")
            return ls if ls and time.time() - ls[0] <= stale else None

        lag = max(1, int(round(ARM_DEV_LAG * AE.RATE)))
        tr = AE.tree(self.robot, plan.get("end_effector"))
        lim_lo, lim_hi = (np.array(x, float) for x in zip(*[
            (lambda lo, hi: (lo + ARM_LIMIT_MARGIN, hi - ARM_LIMIT_MARGIN))(*tr.limits(nm)) for nm in names]))
        chirp = np.zeros(n, bool)
        for sg in plan.get("segments", []):
            if sg.get("kind") == "chirp":
                chirp[int(round(sg["t0"] * AE.RATE)):int(round(sg["t1"] * AE.RATE))] = True

        def why_stop(ls, q_des, check, k=None):
            if ls is None:
                return "stale"
            if side.stats.get("rt/lowcmd", {}).get("count", 0) > lc0:
                return "conflict"
            if stop.is_set():
                return "estop" if info.get("estop") else "stop"
            if not real and shared["real_abort"]:
                return "real_abort"
            if check and real and not dry:
                qa, dqa = meas(ls), meas(ls, "dq")
                out = (qa < lim_lo) | (qa > lim_hi)
                if out.any():
                    j = int(np.argmax(out))
                    info[f"{t}_dev_joint"] = f"{names[j]} {qa[j]:.3f} rad（范围 {lim_lo[j]:.2f}…{lim_hi[j]:.2f}）"
                    return "limit"
                err = np.abs(qa - q_des)
                if k is not None and chirp[min(k, n - 1)]:
                    allow = np.full_like(dev_lim, ARM_DEV_RANGE[1])
                else:
                    allow = dev_lim if k is None else dev_lim + np.abs(q_plan[k] - q_plan[max(0, k - lag)])
                info[f"{t}_dev"] = round(float(err.max()), 3)
                if (err > allow).any():
                    j = int(np.argmax(err / allow))
                    info[f"{t}_dev_joint"] = f"{names[j]} {err[j]:.3f} rad（上限 {allow[j]:.2f}）"
                    return "deviation"
                if float(np.abs(dqa).max()) > ARM_MAX_DQ:
                    return "speed"
            return None

        reason = None
        # ---- enabling (real: gains ramped in, holding the measured pose; simulator: at once)
        t0 = time.time()
        while real:
            ls = fresh()
            s = min(1.0, (time.time() - t0) / ARM_ENABLE_S)
            reason = why_stop(ls, q_start, check=False)
            if reason:
                break
            send(q_start, ff[0], s, ls)
            info["phase"] = "使能（增益渐入）"
            if s >= 1.0:
                break
            pace()
        # ---- the plan: real by wall clock, simulator by simulated time (rt/lowstate tick, ms)
        if reason is None:
            t_run = time.time()
            ls = fresh()
            tick0 = ls[1].get("tick", 0) if ls else 0
            res.update(t_run=t_run, tick_run=tick0)
            ticks = []  # simulator: (receive time, tick) of the last 2 s - its real-time factor
            while True:
                ls = fresh()
                if real:
                    k = int((time.time() - t_run) * AE.RATE)
                else:  # the simulated time now: the last tick extrapolated with the real-time factor (<= 30 ms)
                    if ls and (not ticks or ls[1].get("tick") != ticks[-1][1]):
                        ticks.append((ls[0], ls[1].get("tick", tick0)))
                        ticks = [x for x in ticks if ls[0] - x[0] <= 2.0]
                    rtf = 1.0
                    if len(ticks) > 2 and ticks[-1][0] - ticks[0][0] > 0.3:
                        rtf = min(2.0, max(0.05, (ticks[-1][1] - ticks[0][1]) / 1000.0 / (ticks[-1][0] - ticks[0][0])))
                    t_ms = (ticks[-1][1] + min(30.0, (time.time() - ticks[-1][0]) * rtf * 1000.0)) if ticks else tick0
                    k = int((t_ms - tick0) / 1000.0 * AE.RATE)
                if k >= n:
                    reason = "done"
                    break
                reason = why_stop(ls, q_plan[k], check=True, k=k)
                if reason:
                    break
                send(q_plan[k], ff[k], 1.0, ls)
                info[f"{t}_t"] = round(k / AE.RATE, 2)
                if real or "real" not in info["targets"]:
                    info["elapsed"] = round(k / AE.RATE, 2)
                    info["phase"] = "运行"
                    seg = next((sg for sg in plan["segments"] if sg["t0"] <= k / AE.RATE < sg["t1"]), None)
                    if seg:
                        info["segment"] = seg["label"]
                pace()
        res["reason"] = reason
        res["t_end"] = time.time()
        if real and reason not in ("done",):
            shared["real_abort"] = reason
        info[f"{t}_result"] = reason
        # ---- ending
        if not real:  # the simulator holds the last command by itself
            return
        info["phase"] = {"done": "结束：释放", "stale": "数据中断：释放", "conflict": "检测到其它控制程序：释放",
                         "estop": "急停：原地保持"}.get(reason, "停止：保持")
        if reason not in ("done", "stale", "conflict"):
            ls = fresh()
            if ls is not None:  # hold where the arm is
                q_hold = meas(ls) if not dry else last["q"]
                tau_hold = AE.gravity_ff(self.robot, q_hold, fixed, plan.get("end_effector"))
                th = time.time()
                while time.time() - th < ARM_HOLD_S and fresh() is not None:
                    send(q_hold, tau_hold, 1.0, fresh())
                    pace()
                if reason == "stop" and fresh() is not None:  # back to the start pose, slowly
                    info["phase"] = "停止：回到起始姿态"
                    d = q_start - q_hold
                    dur = max(1.5, 1.875 * float(np.abs(d).max()) / AE.V_MOVE)
                    tm = time.time()
                    while (tm_s := (time.time() - tm) / dur) < 1.0:
                        ls = fresh()
                        sm = 10 * tm_s ** 3 - 15 * tm_s ** 4 + 6 * tm_s ** 5
                        qd = q_hold + sm * d
                        if ls is None or info.get("estop"):
                            break
                        if not dry and (np.abs(meas(ls) - qd) > dev_lim).any():
                            break
                        send(qd, AE.gravity_ff(self.robot, qd, fixed, plan.get("end_effector")), 1.0, ls)
                        pace()
        # release: gains and feed-forward ramped down, then every motor disabled
        info["phase"] = "急停：释放（增益渐降）" if reason == "estop" else "释放（增益渐降）"
        dur = 0.5 if reason in ("stale", "conflict") else (1.5 if reason in ("estop", "deviation", "speed", "limit") else ARM_RELEASE_S)
        s0, q_last, tau_last = last["s"], last["q"], last["tau"]
        tr = time.time()
        while (x := (time.time() - tr) / dur) < 1.0:
            send(q_last, tau_last, s0 * (1.0 - x), side.last.get("rt/lowstate"))
            pace()
        td = time.time()
        while time.time() - td < 0.2:
            ls = side.last.get("rt/lowstate")
            if publish:
                self.publish(t, "rt/lowcmd", "LowCmd_", M.lowcmd_motors(ls[1]["q"] if ls else [], {}, ls[1].get("mode_machine", 0) if ls else 0))
            pace()
        info["phase"] = "已释放"

    # ------------------------------------------------------------------ simulator only
    def reset_sim(self, c):
        cat = str(c.get("category") or "1")
        if cat not in ("1", "2"):
            raise RuntimeError("category: 1 = 物体复位, 2 = 全部复位")
        for _ in range(3):
            self.publish("sim", "rt/reset_pose/cmd", "String_", M.string(cat))
            time.sleep(0.05)
        emit({"type": "event", "event": "sim_reset", "category": cat})

    def set_joints(self, c):
        """Move simulator motors to targets (linear interpolation over ``duration``), others hold their position."""
        if c.get("target", "sim") != "sim":
            raise RuntimeError("关节命令只允许发给仿真")
        ls = self.sides["sim"].last.get("rt/lowstate")
        if not ls or time.time() - ls[0] > 1.0:
            raise RuntimeError("没有收到仿真的 rt/lowstate（仿真是否在运行？）")
        targets = {int(k): float(v) for k, v in (c.get("q") or {}).items()}
        dur = max(0.05, min(10.0, float(c.get("duration") or 1.5)))
        if "reach" in self.activities:
            # move_ee holds the arms with its own rt/lowcmd (which carries the waist, head and internal grippers too):
            # those motors are moved THROUGH the session; a second rt/lowcmd writer would end it and drop the arms
            from launcher.reach_exec import ReachError

            try:
                return self.reach.set_holds({"q": targets, "duration": dur})
            except ReachError as e:
                raise CodedError(e.code, str(e)) from e
        self._check_conflict("sim", ["rt/lowcmd"], bool(c.get("force")))
        q_meas = list(ls[1]["q"])
        # Start from what the previous set_joints commanded, not from the measured positions: under a load the
        # joints sit below their command (an arm holding a basket: ~0.1 rad), and a ramp / hold from the measured
        # value first drops the command by that much - every command made the arms dip and bounce, and motors left
        # out of the command (the waist yaw) crept with the load from command to command. A previous command far
        # from the measured position (another writer - move_ee - moved the motor since) is not used.
        last = getattr(self, "_joints_cmd", {})
        q0 = [last[i] if i in last and abs(last[i] - q_meas[i]) < 0.3 else q_meas[i] for i in range(len(q_meas))]
        self._joints_cmd = {i: q0[i] for i in range(len(q0))}
        self._joints_cmd.update({i: v for i, v in targets.items() if i < len(q0)})
        torque_only = (31, 32, 33, 34) if self.ee == "dex2_5" else ()
        torque_only = tuple(i for i in torque_only if i not in targets)
        # the arms (and the waist yaw) with the real robot's gains (unirobot, launcher/arm_excite.py) instead of the
        # uniform kp 60 / kd 1.5: with kd 1.5 on the shoulders an arm carrying a load swung and wobbled after every move
        gains = {}
        try:
            from launcher.arm_excite import ARM_SLOT0, ROBOTS

            rb = ROBOTS.get(self.robot)
            if rb:
                for side_off in (0, 7):
                    for k in range(7):
                        gains[ARM_SLOT0 + side_off + k] = (float(rb["kp"][k]), float(rb["kd"][k]))
                if rb.get("waist"):
                    gains[int(rb["waist"]["slot"])] = (float(rb["waist"]["kp"]), float(rb["waist"]["kd"]))
        except Exception:  # noqa: BLE001
            gains = {}

        def fn(stop, info):
            t0 = time.time()
            while not stop.is_set():
                s = min(1.0, (time.time() - t0) / dur)
                cur = {i: q0[i] + (v - q0[i]) * s for i, v in targets.items() if i < len(q0)}
                self.publish("sim", "rt/lowcmd", "LowCmd_", M.lowcmd_hold(q0, cur, torque_only=torque_only, gains=gains))
                info["progress"] = round(s, 2)
                if s >= 1.0:
                    break
                time.sleep(0.01)

        self._start_activity("joints", fn, {"targets": {str(k): v for k, v in targets.items()}, "duration": dur})

    # ------------------------------------------------------------------ Dex1 grippers
    def gripper_state(self, side: str = "sim") -> dict:
        """Measured Dex1 motor positions {right, left} (0 closed .. 5.4 open; None: not received)."""
        sd = self.sides[side]
        now = time.time()
        out = {}
        slots = P.DEX1_INTERNAL_SLOTS.get(self.robot)
        ls = sd.last.get("rt/lowstate")
        for s in ("right", "left"):
            if slots and ls and now - ls[0] < 2.0 and slots[s] < len(ls[1]["q"]):
                out[s] = float(ls[1]["q"][slots[s]])
                continue
            st = sd.last.get(f"rt/dex1/{s}/state")
            out[s] = float(st[1]["q"][0]) if st and now - st[0] < 2.0 and st[1].get("q") else None
        return out

    def gripper(self, c):
        """Move the Dex1 grippers of the simulator: {"q": {"right": motor q, "left": motor q}, "duration": s}.
        Wired to the body (G1-D, R1-A7-D: rt/lowcmd 31 / 33): as set_joints - through the move_ee session when one
        runs, so the arms stay held. Wired externally (H2-D, G1: rt/dex1/<side>/cmd): its own topic, any time."""
        if c.get("target", "sim") != "sim":
            raise CodedError("UNSUPPORTED_CAPABILITY", "夹爪命令只允许发给仿真")
        if self.ee != "dex1":
            raise CodedError("UNSUPPORTED_CAPABILITY", f"set_gripper 只支持 Dex1 夹爪（当前末端: {self.ee or '-'}）；"
                                                       "多指手用它自己的 DDS 话题控制")
        q = {k: max(0.0, min(P.DEX1_MOTOR_OPEN, float(v))) for k, v in (c.get("q") or {}).items() if v is not None}
        if not q or any(k not in ("right", "left") for k in q):
            raise CodedError("INVALID_ARGUMENT", "gripper: q {right: motor q, left: motor q}")
        dur = max(0.05, min(10.0, float(c.get("duration") or 1.0)))
        slots = P.DEX1_INTERNAL_SLOTS.get(self.robot)
        if slots:
            return self.set_joints({"target": "sim", "q": {str(slots[k]): v for k, v in q.items()}, "duration": dur,
                                    "force": c.get("force")})
        side = self.sides["sim"]
        topics = {k: f"rt/dex1/{k}/cmd" for k in q}
        missing = [t for t in topics.values() if t not in side.topics]
        if missing:
            raise CodedError("UNSUPPORTED_CAPABILITY", f"该机器人没有夹爪话题 {', '.join(missing)}")
        self._check_conflict("sim", list(topics.values()), bool(c.get("force")))
        now = self.gripper_state("sim")
        start = {k: (now.get(k) if now.get(k) is not None else P.DEX1_MOTOR_OPEN) for k in q}
        clock = self._sim_clock

        def fn(stop, info):
            t0, w0 = clock(), time.time()
            while not stop.is_set():
                t = clock()
                el = (t - t0) if (t is not None and t0 is not None) else (time.time() - w0)
                a = min(1.0, el / dur)
                for k, v in q.items():
                    self.publish("sim", topics[k], "MotorCmds_", M.motor_cmds(start[k] + (v - start[k]) * a))
                info["progress"] = round(a, 2)
                if a >= 1.0 or time.time() - w0 > dur / MIN_RTF + 5.0:
                    break
                time.sleep(0.02)
            for _ in range(5):  # the simulator keeps the last command
                for k, v in q.items():
                    self.publish("sim", topics[k], "MotorCmds_", M.motor_cmds(v))
                time.sleep(0.02)

        self._start_activity("gripper", fn, {"targets": q, "duration": dur})
        return {"via": "rt/dex1"}

    # ------------------------------------------------------------------ replay real commands into the simulator
    def replay(self, c):
        if "sim" not in self.sides:
            raise RuntimeError("未连接仿真")
        d = c["dir"]
        tag = c.get("tag")  # sim_runs/<tag>/: replayed simulator data (baseline / aligned / single)
        sim_dir = os.path.join(d, "sim_runs", tag) if tag else d
        speed = max(0.1, min(4.0, float(c.get("speed") or 1.0)))
        cmd_topics = {t: ty for t, ty, k in P.robot_topics(self.robot, self.ee) if k == "cmd"}
        events = []
        for topic, ty in cmd_topics.items():
            path = os.path.join(d, M.rec_filename("real", topic))
            if os.path.isfile(path):
                events += [(t, topic, ty, payload) for t, payload in M.read_records(path)]
        if not events:
            raise RuntimeError("录制中没有真机命令话题，无法回放")
        events.sort(key=lambda e: e[0])
        t_first, t_last = events[0][0], events[-1][0]
        reset = c.get("reset", True)

        if self.recording is not None:
            raise RuntimeError("正在录制，请先停止录制再回放")
        self._check_conflict("sim", sorted({e[1] for e in events}), bool(c.get("force")))

        def fn(stop, info):
            sim = self.sides["sim"]
            if reset:
                self.reset_sim({"category": "2"})
                time.sleep(2.0)
            for topic in sim.topics:  # drop old simulator files of this run
                try:
                    os.remove(os.path.join(sim_dir, M.rec_filename("sim", topic)))
                except OSError:
                    pass
            wall0 = time.time()
            # record the simulator's response on the time line of the real recording
            self.record_start({"dir": sim_dir, "sides": ["sim"], "kinds": ["state"], "purpose": "replay",
                               "tmap": lambda now: t_first + (now - wall0) * speed})
            sent = 0
            try:
                for t, topic, ty, payload in events:
                    if stop.is_set():
                        break
                    due = wall0 + (t - t_first) / speed
                    delay = due - time.time()
                    if delay > 0:
                        time.sleep(delay)
                    self.publish("sim", topic, ty, M.TYPES[ty].deserialize(payload))
                    sent += 1
                    info["progress"] = round((t - t_first) / max(1e-6, t_last - t_first), 3)
                    info["sent"] = sent
                if not stop.is_set():
                    time.sleep(0.5)  # let the response settle
            finally:
                rec = self.recording
                if rec is not None and rec.get("purpose") == "replay":
                    info["sim_samples"] = sum(rec["counts"].values())
                    self.record_stop()

        self._start_activity("replay", fn, {"dir": d, "tag": tag, "progress": 0.0, "sent": 0, "events": len(events),
                                            "duration": round((t_last - t_first) / speed, 1)})

    # ------------------------------------------------------------------ command dispatch
    def handle(self, c: dict, estop_seq: int | None = None):
        cmd = c.get("cmd")
        rid = c.get("id")
        # the e-stop counter when the command line was read (stdin_loop), before any later e-stop line
        self._cmd_ctx.estop_seq = self.estop_seq if estop_seq is None else estop_seq
        try:
            if cmd == "snapshot":
                emit(self.snapshot())
            elif cmd == "record_start":
                self.record_start(c)
            elif cmd == "record_stop":
                self.record_stop(c)
            elif cmd == "mirror":
                if c.get("on") and "real" not in self.sides:
                    raise RuntimeError("未连接真机")
                if c.get("on") and "reach" in self.activities:
                    raise CodedError("CONTROL_CONFLICT", "move_ee 正在控制手臂：先 release_arms")
                if c.get("on"):
                    self._check_conflict("sim", [t for t, _, k in P.robot_topics(self.robot, self.ee) if k == "cmd"],
                                         bool(c.get("force")))
                self.mirror = bool(c.get("on"))
                emit({"type": "event", "event": "mirror", "on": self.mirror})
            elif cmd == "base":
                dur = max(0.05, min(10.0, float(c.get("duration") or 1.0)))
                c = {**c, "segments": [[dur, c.get("lin", 0.0), c.get("ang", 0.0), c.get("lift", 0.0)]],
                     "name": "base"}
                self.base_sequence(c)
            elif cmd == "estop":
                self.estop(c)
            elif cmd == "stop_activity":
                act = self.activities.get(c.get("name"))
                if act:
                    act["stop"].set()
            elif cmd == "reset_sim":
                self.reset_sim(c)
            elif cmd in ("set_joints", "gripper"):
                data = (self.set_joints if cmd == "set_joints" else self.gripper)(c)
                emit({"type": "reply", "id": rid, "ok": True, "data": data or {"via": "rt/lowcmd"}})
                return
            elif cmd == "gripper_state":
                emit({"type": "reply", "id": rid, "ok": True,
                      "data": {"q": self.gripper_state(c.get("target") or "sim"),
                               "busy": bool("gripper" in self.activities or "joints" in self.activities
                                            or self.reach.holds_busy())}})
                return
            elif cmd == "replay":
                self.replay(c)
            elif cmd == "arm_excite":
                self.arm_excite(c)
            elif cmd == "sim_json":
                side = self.sides["sim"]
                out = {}
                for topic in ("rt/sim_state", "rt/rewards_state"):
                    last = side.raw.get(topic)
                    if last and time.time() - last[0] < 3.0:
                        out[topic] = {"age": round(time.time() - last[0], 3), "data": last[1]}
                emit({"type": "reply", "id": rid, "ok": True, "data": out})
                return
            elif cmd in ("reach_goal", "reach_cancel", "reach_release", "reach_get", "reach_pose", "reach_check", "reach_cameras"):
                from launcher.reach_exec import ReachError

                try:
                    data = {"reach_goal": lambda: self.reach.goal(c), "reach_cancel": lambda: self.reach.cancel(c.get("goal_id")),
                            "reach_release": self.reach.release, "reach_get": lambda: self.reach.get(c.get("goal_id")),
                            "reach_pose": lambda: self.reach.tcp_pose(c.get("target") or "sim"),
                            "reach_check": lambda: self.reach.check(c),
                            "reach_cameras": lambda: self.reach.camera_views(c.get("target") or "sim")}[cmd]()
                except ReachError as e:
                    raise CodedError(e.code, str(e)) from e
                emit({"type": "reply", "id": rid, "ok": True, "data": data})
                return
            elif cmd == "quit":
                self.running = False
            else:
                raise RuntimeError(f"未知命令 {cmd}")
            if rid is not None:
                emit({"type": "reply", "id": rid, "ok": True})
        except Exception as e:
            if rid is not None:
                emit({"type": "reply", "id": rid, "ok": False, "error": str(e),
                      "code": getattr(e, "code", "INVALID_SIM_STATE" if isinstance(e, RuntimeError) else "BACKEND_ERROR")})
            else:
                emit({"type": "error", "msg": str(e)})

    def stdin_loop(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                c = json.loads(line)
            except ValueError:
                emit({"type": "error", "msg": f"bad command: {line[:100]}"})
                continue
            threading.Thread(target=self.handle, args=(c, self.estop_seq), daemon=True).start()
            if c.get("cmd") == "quit":
                break
        # launcher gone / quit: stop everything that moves (the arm excitation holds, then releases the arms gently)
        self.estop()
        arm = self.activities.get("arm_excite")
        if arm:
            arm["thread"].join(timeout=8.0)
        self.record_stop()
        self.running = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", required=True, help="sim_main.py --robot_type (robots without a profile: generic)")
    ap.add_argument("--ee", default="")
    ap.add_argument("--gear", default=P.DEFAULT_GEAR)
    ap.add_argument("--sim-domain", type=int, default=1)
    ap.add_argument("--sim-iface", default="")
    ap.add_argument("--real-domain", type=int, default=0)
    ap.add_argument("--real-iface", default="")
    ap.add_argument("--snapshot-hz", type=float, default=5.0)
    a = ap.parse_args()
    if a.real_iface and a.real_domain == a.sim_domain:
        emit({"type": "fatal", "msg": "真机与仿真必须使用不同的 DDS 域（真机 0，仿真 1）"})
        return 2
    try:
        w = Worker(a)
    except Exception as e:
        emit({"type": "fatal", "msg": f"DDS 初始化失败: {e}"})
        return 1
    emit({"type": "ready", "sides": {k: {"domain": s.domain, "iface": s.iface} for k, s in w.sides.items()}})
    threading.Thread(target=w.poll_loop, daemon=True).start()
    threading.Thread(target=w.stdin_loop, daemon=True).start()
    period = 1.0 / max(0.5, a.snapshot_hz)
    while w.running:
        time.sleep(period)
        try:
            emit(w.snapshot())
        except Exception as e:
            emit({"type": "error", "msg": f"snapshot: {e}"})
    time.sleep(0.6)
    _KEEP.append(w)  # no DDS destructors at exit (os._exit): they can crash while a reader thread is still in take()
    return 0


_KEEP: list = []

if __name__ == "__main__":
    os._exit(main() or 0)
