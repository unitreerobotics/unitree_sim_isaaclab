# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""The DDS worker process (launcher/dds_worker.py) seen from the launcher: start / restart, commands, latest
snapshot, events, and the recordings it writes (data/launcher/recordings/<id>/)."""

from __future__ import annotations

import collections
import itertools
import json
import os
import shutil
import subprocess
import threading
import time
from typing import Optional

from launcher.config import RECORDINGS_DIR, REAL_DOMAIN, REPO, SIM_DOMAIN, load_settings
from launcher.errors import ApiError
from launcher import robot_profiles as P

WORKER = os.path.join(REPO, "launcher", "dds_worker.py")


class DdsLink:
    def __init__(self):
        self.proc: Optional[subprocess.Popen] = None
        self.config: Optional[dict] = None
        self.snapshot: Optional[dict] = None
        self.ready = False
        self.fatal: Optional[str] = None
        self.events = collections.deque(maxlen=200)  # (seq, event dict)
        self._seq = itertools.count(1)
        self._rid = itertools.count(1)
        self._pending = {}
        self._lock = threading.Lock()
        self.current_recording: Optional[dict] = None
        self.last_reach_end: Optional[dict] = None  # {"reason", "time"} of the last move_ee session that ended

    # ------------------------------------------------------------------ process
    def connect(self, robot: str, end_effector: str = "", real_iface: str = "", gear: str = P.DEFAULT_GEAR,
                sim: bool = True, sim_iface: str = "") -> dict:
        """(Re)start the worker for a robot; real_iface empty = simulator only. sim_iface: the simulator's DDS
        interface ("" = chosen by the DDS library, as the simulator does by default)."""
        cfg = {"robot": robot, "end_effector": end_effector or "", "real_iface": real_iface or "", "gear": gear,
               "sim_iface": sim_iface or ""}
        if self.proc and self.proc.poll() is None and cfg == self.config:
            return self.status()
        self.disconnect()
        argv = [load_settings()["python"], "-u", WORKER, "--robot", robot, "--ee", cfg["end_effector"],
                "--gear", gear, "--sim-domain", str(SIM_DOMAIN), "--real-domain", str(REAL_DOMAIN)]
        if real_iface:
            argv += ["--real-iface", real_iface]
        if sim_iface:
            argv += ["--sim-iface", sim_iface]
        self.last_reach_end = None
        self.config, self.ready, self.fatal, self.snapshot = cfg, False, None, None
        self.proc = subprocess.Popen(argv, cwd=REPO, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, text=True, bufsize=1, start_new_session=True)
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
        threading.Thread(target=self._read_err, args=(self.proc,), daemon=True).start()
        t0 = time.time()
        while time.time() - t0 < 10 and not self.ready and not self.fatal and self.proc.poll() is None:
            time.sleep(0.05)
        if not self.ready:
            msg = self.fatal or f"DDS 进程未启动（返回码 {self.proc.poll()}）"
            self.disconnect()
            self.fatal = msg
            raise RuntimeError(msg)
        self._event({"event": "connected", "config": cfg})
        return self.status()

    def disconnect(self):
        p, self.proc = self.proc, None
        if p and p.poll() is None:
            try:
                p.stdin.write(json.dumps({"cmd": "quit"}) + "\n")
                p.stdin.flush()
                p.wait(timeout=3)
            except Exception:
                p.kill()
        self.ready = False
        self.snapshot = None
        self.current_recording = None

    @property
    def connected(self) -> bool:
        return bool(self.proc and self.proc.poll() is None and self.ready)

    def _read(self, proc):
        for line in proc.stdout:
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            t = msg.get("type")
            if t == "snapshot":
                self.snapshot = msg
            elif t == "ready":
                self.ready = True
            elif t == "fatal":
                self.fatal = msg.get("msg")
            elif t == "reply":
                slot = self._pending.get(msg.get("id"))
                if slot is not None:
                    slot["reply"] = msg
                    slot["ev"].set()
            elif t in ("event", "error"):
                self._on_event(msg)
        if proc is self.proc:
            self.ready = False
            self._event({"event": "worker_exit", "returncode": proc.poll()})

    def _read_err(self, proc):
        for line in proc.stderr:
            line = line.rstrip()
            if line:
                self._event({"event": "stderr", "msg": line[:500]})

    def _event(self, ev: dict):
        ev = {"time": time.time(), **ev}
        self.events.append((next(self._seq), ev))

    def _on_event(self, msg: dict):
        if msg.get("type") == "error":
            self._event({"event": "error", "msg": msg.get("msg")})
            return
        ev = msg.get("event")
        if ev == "reach_session_end":
            self.last_reach_end = {"reason": msg.get("reason"), "time": time.time()}
        if ev == "record_stopped" and msg.get("purpose", "record") == "record":
            self._finish_recording(msg)
        elif ev == "replay_done":
            d = (msg.get("info") or {}).get("dir")
            if d:
                meta = read_meta(os.path.basename(d))
                if meta is not None:
                    meta["sim_source"] = "replay"
                    meta["replayed_at"] = time.time()
                    meta["replay_complete"] = not msg.get("stopped") and not msg.get("error")
                    tag = (msg.get("info") or {}).get("tag")
                    if tag and meta["replay_complete"]:
                        meta["replay_tag"] = tag  # sim_runs/<tag>/ written by this replay
                    write_meta(os.path.basename(d), meta)
        self._event({k: v for k, v in msg.items() if k != "type"})

    def events_since(self, since: int) -> list:
        return [{"seq": s, **e} for s, e in list(self.events) if s > since]

    def last_seq(self) -> int:
        return self.events[-1][0] if self.events else 0

    def wait_event(self, names, since: int, timeout: float) -> Optional[dict]:
        """The first event after ``since`` whose name is in ``names`` (None: timeout / worker gone). The worker's
        activities end with "<activity>_done"; the 5 Hz snapshot is too coarse (and too late) to wait on."""
        t0 = time.time()
        while time.time() - t0 < timeout and self.connected:
            for e in self.events_since(since):
                if e.get("event") in names:
                    return e
            time.sleep(0.05)
        return None

    # ------------------------------------------------------------------ commands
    def call(self, cmd: str, timeout: float = 5.0, **kw) -> dict:
        if not self.connected:
            raise ApiError("INVALID_SIM_STATE", "DDS 未连接：请先在“真机校准”页连接（或启动仿真后由 Agent 自动连接）")
        rid = next(self._rid)
        slot = {"ev": threading.Event(), "reply": None}
        self._pending[rid] = slot
        try:
            with self._lock:
                self.proc.stdin.write(json.dumps({"cmd": cmd, "id": rid, **kw}) + "\n")
                self.proc.stdin.flush()
            if not slot["ev"].wait(timeout):
                raise ApiError("TIMEOUT", f"DDS 进程无响应（{cmd}）")
            r = slot["reply"]
            if not r.get("ok"):
                raise ApiError(r.get("code") or "BACKEND_ERROR", r.get("error") or "失败")
            return r
        finally:
            self._pending.pop(rid, None)

    def status(self) -> dict:
        return {"connected": self.connected, "config": self.config, "fatal": self.fatal,
                "snapshot": self.snapshot, "recording": self.current_recording}

    # ------------------------------------------------------------------ recordings
    def start_recording(self, label: str, mode: str, notes: str = "", max_hz: float = 0.0) -> dict:
        if self.current_recording:
            raise RuntimeError("已在录制")
        cfg = self.config or {}
        rid = time.strftime("%Y%m%d_%H%M%S") + "_" + cfg.get("robot", "robot")
        safe = "".join(ch for ch in (label or "") if ch.isalnum() or ch in "-_")[:30]
        if safe:
            rid += "_" + safe
        d = os.path.join(RECORDINGS_DIR, rid)
        meta = {"id": rid, "label": label, "notes": notes, "mode": mode, "robot": cfg.get("robot"),
                "end_effector": cfg.get("end_effector"), "gear": cfg.get("gear"), "real_iface": cfg.get("real_iface"),
                "sim_domain": SIM_DOMAIN, "real_domain": REAL_DOMAIN, "created": time.time(),
                "sim_source": "mirror" if mode == "mirror" else ("live" if mode in ("sim", "excite_sim") else None),
                "sim_task": ((self.snapshot or {}).get("sides", {}).get("sim", {}) or {}).get("task")}
        os.makedirs(d, exist_ok=True)
        write_meta(rid, meta)
        self.call("record_start", dir=d, max_hz=max_hz)
        self.current_recording = meta
        return meta

    def stop_recording(self) -> Optional[dict]:
        if not self.current_recording:
            return None
        rec = self.current_recording
        try:
            self.call("record_stop")
        finally:
            t0 = time.time()
            while self.current_recording is rec and time.time() - t0 < 3:
                time.sleep(0.05)
        return read_meta(rec["id"])

    def _finish_recording(self, msg: dict):
        rid = os.path.basename(msg.get("dir", ""))
        meta = read_meta(rid) or {"id": rid}
        meta.update(start=msg.get("start"), end=msg.get("end"), duration=round(msg.get("end", 0) - msg.get("start", 0), 2),
                    counts=msg.get("counts"))
        write_meta(rid, meta)
        self.current_recording = None


# ---------------------------------------------------------------------------------------------- recording files
def rec_dir(rid: str) -> str:
    if not rid or "/" in rid or rid.startswith("."):
        raise ValueError("bad recording id")
    return os.path.join(RECORDINGS_DIR, rid)


def sim_run_tags(rid: str) -> list:
    """Tags of a recording's ``sim_runs/<tag>/`` replayed-simulator data (e.g. baseline / aligned / single).

    Old recordings keep their simulator data at the recording root (no ``sim_runs/``), so this returns [] there.
    """
    d = os.path.join(rec_dir(rid), "sim_runs")
    if not os.path.isdir(d):
        return []
    return sorted((n for n in os.listdir(d) if os.path.isdir(os.path.join(d, n))), reverse=True)


def read_meta(rid: str) -> Optional[dict]:
    try:
        with open(os.path.join(rec_dir(rid), "meta.json")) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def write_meta(rid: str, meta: dict):
    p = os.path.join(rec_dir(rid), "meta.json")
    with open(p + ".tmp", "w") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
    os.replace(p + ".tmp", p)


def list_recordings() -> list:
    out = []
    if not os.path.isdir(RECORDINGS_DIR):
        return out
    for rid in sorted(os.listdir(RECORDINGS_DIR), reverse=True):
        meta = read_meta(rid)
        if meta is None:
            continue
        d = rec_dir(rid)
        files = [f for f in os.listdir(d) if f.endswith(".bin")]
        meta["size"] = sum(os.path.getsize(os.path.join(d, f)) for f in files)
        meta["has_real"] = any(f.startswith("real__") for f in files)
        meta["has_sim"] = any(f.startswith("sim__") for f in files) or bool(sim_run_tags(rid))
        meta["sim_runs"] = sim_run_tags(rid)
        meta["has_analysis"] = os.path.isfile(os.path.join(d, "analysis.json"))
        meta["has_arm"] = os.path.isfile(os.path.join(d, "arm_excite.json"))  # an arm excitation that ran
        out.append(meta)
    return out


def delete_recording(rid: str):
    shutil.rmtree(rec_dir(rid))
