# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Background processes (simulator, task generation, checks) with captured logs."""

from __future__ import annotations

import collections
import itertools
import os
import re
import signal
import subprocess
import threading
import time
from typing import Callable, Optional

from launcher.config import REPO

_ids = itertools.count(1)
ANSI = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]")


class Job:
    """A child process in its own session (process group); stdout + stderr in a ring buffer."""

    def __init__(self, kind: str, title: str, argv: list, env: Optional[dict] = None, cwd: str = REPO,
                 on_line: Optional[Callable[["Job", str], None]] = None, meta: Optional[dict] = None,
                 max_lines: int = 5000):
        self.id = f"{kind}-{next(_ids)}"
        self.kind, self.title, self.argv, self.meta = kind, title, argv, dict(meta or {})
        self.lines = collections.deque(maxlen=max_lines)
        self.seq = 0  # number of lines produced so far
        self.started = time.time()
        self.ended: Optional[float] = None
        self.returncode: Optional[int] = None
        self.stop_requested = False
        self._on_line = on_line
        self._lock = threading.Lock()
        full_env = {**os.environ, "PYTHONUNBUFFERED": "1", "OMNI_KIT_ACCEPT_EULA": "YES", "PROJECT_ROOT": REPO,
                    **(env or {})}
        full_env = {k: v for k, v in full_env.items() if v is not None}  # env value None: not inherited
        self.proc = subprocess.Popen(argv, cwd=cwd, env=full_env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, start_new_session=True, bufsize=1, text=True,
                                     errors="replace")
        self.pid = self.proc.pid
        threading.Thread(target=self._pump, daemon=True, name=f"job-{self.id}").start()

    # ------------------------------------------------------------------ output
    def _pump(self):
        for raw in self.proc.stdout:
            line = ANSI.sub("", raw.rstrip("\n"))
            with self._lock:
                self.lines.append((self.seq, line))
                self.seq += 1
            if self._on_line:
                try:
                    self._on_line(self, line)
                except Exception:
                    pass
        self.returncode = self.proc.wait()
        self.ended = time.time()
        if self._on_line:
            try:
                self._on_line(self, None)  # end of process
            except Exception:
                pass

    def log(self, since: int = 0, limit: int = 2000) -> dict:
        """Lines with sequence number >= since (at most ``limit``, the newest)."""
        with self._lock:
            lines = [(s, l) for s, l in self.lines if s >= since]
            seq = self.seq
        if len(lines) > limit:
            lines = lines[-limit:]
        return {"lines": [l for _, l in lines], "first": lines[0][0] if lines else seq, "next": seq}

    def tail(self, n: int = 50) -> list:
        with self._lock:
            return [l for _, l in list(self.lines)[-n:]]

    # ------------------------------------------------------------------ control
    @property
    def running(self) -> bool:
        return self.returncode is None

    def stop(self, grace: float = 20.0):
        """SIGINT to the process group (sim_main.py cleans up on it), then SIGTERM / SIGKILL."""
        if not self.running:
            return
        self.stop_requested = True

        def _escalate():
            for sig, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
                if not self.running:
                    return
                try:
                    os.killpg(self.pid, sig)
                except ProcessLookupError:
                    return
                except PermissionError:
                    try:
                        self.proc.send_signal(sig)
                    except ProcessLookupError:
                        return
                t0 = time.time()
                while self.running and time.time() - t0 < wait:
                    time.sleep(0.1)

        threading.Thread(target=_escalate, daemon=True).start()

    def info(self) -> dict:
        return {"id": self.id, "kind": self.kind, "title": self.title, "pid": self.pid, "running": self.running,
                "returncode": self.returncode, "started": self.started, "ended": self.ended,
                "stop_requested": self.stop_requested, "meta": self.meta}


class JobManager:
    def __init__(self, keep: int = 30):
        self.jobs: "collections.OrderedDict[str, Job]" = collections.OrderedDict()
        self.keep = keep
        self._lock = threading.Lock()

    def start(self, *args, **kwargs) -> Job:
        job = Job(*args, **kwargs)
        with self._lock:
            self.jobs[job.id] = job
            finished = [k for k, j in self.jobs.items() if not j.running]
            while len(self.jobs) > self.keep and finished:
                self.jobs.pop(finished.pop(0), None)
        return job

    def get(self, job_id: str) -> Optional[Job]:
        return self.jobs.get(job_id)

    def list(self, kind: Optional[str] = None) -> list:
        return [j.info() for j in reversed(self.jobs.values()) if kind is None or j.kind == kind]

    def stop_all(self):
        for j in list(self.jobs.values()):
            j.stop(grace=10.0)
