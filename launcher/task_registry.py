# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""The project's task registry as sim_main.py sees it: launcher/registry_dump.py imports ``tasks`` in the Isaac Lab
environment (no Isaac Sim start) and lists gym.registry. The result is cached (data/launcher/task_registry.json) with a
fingerprint of tasks/ and robots/; when a file there changes it is refreshed in the background, meanwhile the catalog
falls back to the static scan of launcher/catalog.py."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import threading
import time

from launcher.config import DATA_DIR, REPO, load_settings

CACHE = os.path.join(DATA_DIR, "task_registry.json")
SCRIPT = os.path.join(REPO, "launcher", "registry_dump.py")
WATCH = ("tasks", "robots")  # importing tasks imports the robot configurations too
CHECK_INTERVAL = 3.0  # [s] between fingerprint checks


def fingerprint() -> str:
    h = hashlib.sha1()
    for d in WATCH:
        for root, dirs, files in os.walk(os.path.join(REPO, d)):
            dirs[:] = sorted(x for x in dirs if x != "__pycache__" and not x.startswith("."))
            for f in sorted(files):
                if f.endswith(".py"):
                    p = os.path.join(root, f)
                    try:
                        st = os.stat(p)
                    except OSError:
                        continue
                    h.update(f"{os.path.relpath(p, REPO)}:{st.st_mtime_ns}:{st.st_size};".encode())
    return h.hexdigest()


class TaskRegistry:
    def __init__(self):
        self._lock = threading.Lock()
        self._refreshing = False
        self._last_check = 0.0
        self._fp = None
        self.data = self._load()  # {"fingerprint", "time", "ok", "tasks" | "error", "seconds"}

    def _load(self):
        try:
            with open(CACHE) as f:
                return json.load(f)
        except (OSError, ValueError):
            return None

    def _save(self, data):
        os.makedirs(DATA_DIR, exist_ok=True)
        with open(CACHE + ".tmp", "w") as f:
            json.dump(data, f)
        os.replace(CACHE + ".tmp", CACHE)

    # ------------------------------------------------------------------ refresh
    def _refresh(self, fp: str):
        t0 = time.time()
        try:
            r = subprocess.run([load_settings()["python"], "-u", SCRIPT], cwd=REPO, capture_output=True, text=True,
                               timeout=240, env={**os.environ, "PROJECT_ROOT": REPO, "OMNI_KIT_ACCEPT_EULA": "YES"})
            line = next((l for l in r.stdout.splitlines() if l.startswith("REGISTRY_JSON ")), None)
            if line is None:
                tail = (r.stderr or r.stdout).strip().splitlines()[-15:]
                res = {"ok": False, "error": f"registry_dump.py exited {r.returncode}:\n" + "\n".join(tail)}
            else:
                res = json.loads(line[len("REGISTRY_JSON "):])
        except subprocess.TimeoutExpired:
            res = {"ok": False, "error": "importing tasks took longer than 240 s"}
        except Exception as e:
            res = {"ok": False, "error": f"{type(e).__name__}: {e}"}
        res.update(fingerprint=fp, time=time.time(), seconds=round(time.time() - t0, 1))
        with self._lock:
            self.data = res
            self._refreshing = False
        try:
            self._save(res)
        except OSError:
            pass

    def refresh(self, wait: bool = False):
        """Start a refresh (if none runs); wait=True blocks until it is done."""
        fp = fingerprint()
        with self._lock:
            self._fp, self._last_check = fp, time.time()
            start = not self._refreshing
            self._refreshing = True
        if start:
            t = threading.Thread(target=self._refresh, args=(fp,), daemon=True, name="task-registry")
            t.start()
            if wait:
                t.join()
        elif wait:
            while self._refreshing:
                time.sleep(0.2)

    # ------------------------------------------------------------------ access
    def current(self):
        """The registry if it matches the source files, else None (and a refresh is started)."""
        if time.time() - self._last_check > CHECK_INTERVAL:
            self._fp, self._last_check = fingerprint(), time.time()
        data = self.data
        if data and data.get("fingerprint") == self._fp:
            return data
        if not self._refreshing:
            self.refresh()
        return None

    def status(self) -> dict:
        data, cur = self.data, self.current()
        return {"source": "registry" if cur and cur.get("ok") else "static",
                "refreshing": self._refreshing,
                "error": cur.get("error") if cur and not cur.get("ok") else None,
                "seconds": (cur or {}).get("seconds"), "time": (data or {}).get("time")}


REGISTRY = TaskRegistry()
