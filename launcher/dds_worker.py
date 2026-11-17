# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""DDS worker: the launcher's only DDS process. Connects the simulator (domain 1) and, optionally, the real robot
(domain 0 on a given network interface) at the same time.

It runs as a child process of the launcher (launcher/dds_link.py) because a CycloneDDS domain cannot be re-created
in a running process (changing the robot / interface = restarting the worker). Protocol: one JSON object per line,
commands on stdin, events on stdout ({"type": "snapshot" | "event" | "error" | "ready", ...}).

Features: topic monitor (rates, latest values), recording of all topics of both sides (raw messages, lossless),
mirroring the real robot's commands into the simulator, replaying recorded real commands into the simulator while
recording its response, mobile base excitation sequences (real robot only with an explicit confirmation, speed caps,
command timeout on the robot side), e-stop, simulator reset and joint targets (simulator only).

Safety: the worker never sends joint commands (rt/lowcmd) to the real robot. When the launcher goes away (stdin
closed) it stops every command stream, sends zero base commands and exits.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
import traceback

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication  # noqa: E402
from cyclonedds.domain import Domain, DomainParticipant  # noqa: E402
from cyclonedds.pub import DataWriter  # noqa: E402
from cyclonedds.qos import Policy, Qos  # noqa: E402
from cyclonedds.sub import DataReader  # noqa: E402
from cyclonedds.topic import Topic  # noqa: E402

from launcher import dds_msgs as M  # noqa: E402
from launcher import robot_profiles as P  # noqa: E402

REAL_CAPS = {"lin": 0.5, "ang": 1.0, "lift": 1.0}  # hard limits of base commands to the real robot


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
        self._pubs = {}  # instance handle -> DcpsPublication of other participants
        self._pub_reader = BuiltinDataReader(self.dp, BuiltinTopicDcpsPublication)
        self._pub_lock = threading.Lock()
        ignore_own = Qos(Policy.IgnoreLocal.Participant)
        for topic, type_name, kind in topics:
            if topic in self.topics:
                continue
            t = Topic(self.dp, topic, M.TYPES[type_name])
            self.topics[topic] = {"type": type_name, "kind": kind, "topic": t,
                                  "reader": DataReader(self.dp, t, qos=ignore_own)}
            self.stats[topic] = {"count": 0, "last": 0.0, "hz": 0.0, "_win": []}

    def external_writers(self) -> dict:
        """topic -> number of writers of other participants (e.g. a teleoperation client publishing rt/lowcmd).
        A writer that exits cleanly disappears at once; a killed one after the DDS lease (~10 s)."""
        with self._pub_lock:
            try:
                for smp in self._pub_reader.take(N=256):
                    h = smp.sample_info.instance_handle
                    if type(smp).__name__ == "InvalidSample" or not smp.sample_info.valid_data:
                        self._pubs.pop(h, None)
                    elif smp.participant_key != self.dp.guid:
                        self._pubs[h] = smp.topic_name
            except Exception:
                pass
            out = {}
            for t in self._pubs.values():
                out[t] = out.get(t, 0) + 1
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
        self.running = True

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
        """segments [[duration, lin, ang, lift], ...] published at ``rate`` Hz to the targets."""
        if not P.get_robot(self.robot).get("base"):
            raise RuntimeError("该机器人没有移动底盘")
        targets = self._targets(c)
        for t in targets:
            self._check_conflict(t, self._base_topics(), bool(c.get("force")))
        segs = [(float(d), float(l), float(a), float(z)) for d, l, a, z in c["segments"]]
        rate = float(c.get("rate") or 50.0)
        total = sum(s[0] for s in segs)
        name = c.get("name") or "base"

        def fn(stop, info):
            t0 = time.time()
            for i, (dur, l, a, z) in enumerate(segs):
                seg_end = t0 + sum(s[0] for s in segs[:i + 1])
                while time.time() < seg_end and not stop.is_set():
                    self._send_base(targets, l, a, z)
                    info["elapsed"] = round(time.time() - t0, 2)
                    info["segment"] = i
                    time.sleep(1.0 / rate)
                if stop.is_set():
                    break
            for _ in range(10):  # end with zero commands
                self._send_base(targets, 0.0, 0.0, 0.0)
                time.sleep(1.0 / rate)

        self._start_activity(name, fn, {"targets": targets, "total": round(total, 2), "elapsed": 0.0, "segment": 0})

    def estop(self, c=None):
        for act in list(self.activities.values()):
            act["stop"].set()
        self.mirror = False
        targets = [t for t in self.commanded if t in self.sides]  # never interfere with other senders
        if P.get_robot(self.robot).get("base"):
            for _ in range(25):  # 0.5 s of zero base / lift commands
                try:
                    self._send_base(targets, 0.0, 0.0, 0.0)
                except Exception:
                    pass
                time.sleep(0.02)
        emit({"type": "event", "event": "estop", "targets": targets})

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
        self._check_conflict("sim", ["rt/lowcmd"], bool(c.get("force")))
        q0 = list(ls[1]["q"])
        targets = {int(k): float(v) for k, v in (c.get("q") or {}).items()}
        dur = max(0.05, min(10.0, float(c.get("duration") or 1.5)))
        torque_only = (31, 32, 33, 34) if self.ee == "dex2_5" else ()
        torque_only = tuple(i for i in torque_only if i not in targets)

        def fn(stop, info):
            t0 = time.time()
            while not stop.is_set():
                s = min(1.0, (time.time() - t0) / dur)
                cur = {i: q0[i] + (v - q0[i]) * s for i, v in targets.items() if i < len(q0)}
                self.publish("sim", "rt/lowcmd", "LowCmd_", M.lowcmd_hold(q0, cur, torque_only=torque_only))
                info["progress"] = round(s, 2)
                if s >= 1.0:
                    break
                time.sleep(0.01)

        self._start_activity("joints", fn, {"targets": {str(k): v for k, v in targets.items()}, "duration": dur})

    # ------------------------------------------------------------------ replay real commands into the simulator
    def replay(self, c):
        if "sim" not in self.sides:
            raise RuntimeError("未连接仿真")
        d = c["dir"]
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
            for topic in sim.topics:  # drop old simulator files of this recording
                try:
                    os.remove(os.path.join(d, M.rec_filename("sim", topic)))
                except OSError:
                    pass
            wall0 = time.time()
            # record the simulator's response on the time line of the real recording
            self.record_start({"dir": d, "sides": ["sim"], "kinds": ["state"], "purpose": "replay",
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

        self._start_activity("replay", fn, {"dir": d, "progress": 0.0, "sent": 0, "events": len(events),
                                            "duration": round((t_last - t_first) / speed, 1)})

    # ------------------------------------------------------------------ command dispatch
    def handle(self, c: dict):
        cmd = c.get("cmd")
        rid = c.get("id")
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
                if c.get("on"):
                    self._check_conflict("sim", [t for t, _, k in P.robot_topics(self.robot, self.ee) if k == "cmd"],
                                         bool(c.get("force")))
                self.mirror = bool(c.get("on"))
                emit({"type": "event", "event": "mirror", "on": self.mirror})
            elif cmd == "base_sequence":
                self.base_sequence(c)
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
            elif cmd == "set_joints":
                self.set_joints(c)
            elif cmd == "replay":
                self.replay(c)
            elif cmd == "sim_json":
                side = self.sides["sim"]
                out = {}
                for topic in ("rt/sim_state", "rt/rewards_state"):
                    last = side.raw.get(topic)
                    if last and time.time() - last[0] < 3.0:
                        out[topic] = {"age": round(time.time() - last[0], 3), "data": last[1]}
                emit({"type": "reply", "id": rid, "ok": True, "data": out})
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
            threading.Thread(target=self.handle, args=(c,), daemon=True).start()
            if c.get("cmd") == "quit":
                break
        # launcher gone / quit: stop everything that moves
        self.estop()
        self.record_stop()
        self.running = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", required=True, help="sim_main.py --robot_type (robots without a profile: generic)")
    ap.add_argument("--ee", default="")
    ap.add_argument("--gear", default="low")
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
    return 0


if __name__ == "__main__":
    os._exit(main() or 0)
