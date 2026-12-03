# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""The simulator process (one at a time: all simulators share DDS domain 1 and the image server ports)."""

from __future__ import annotations

import os
import threading
import time
from typing import Optional

from launcher import catalog, ports
from launcher.config import REPO, load_settings, update_settings
from launcher.errors import ApiError
from launcher.jobs import Job, JobManager
from launcher.sim_api_client import SimApiClient

_ENV_CAMERA_CALIB = os.environ.get("UNITREE_CAMERA_CALIB")  # the launcher's own setting, used when a launch has none


def _calib_module():
    """tasks/common_config/camera_calibration.py as a plain module (its package would import Isaac Lab)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        "_unitree_camera_calibration", os.path.join(REPO, "tasks", "common_config", "camera_calibration.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

# (substring of a sim_main.py log line, phase, progress 0..100, label)
PHASES = [
    ("create environment...", "env", 20, "创建仿真环境（首次启动需编译着色器 / 转换 URDF，较慢）"),
    ("create environment success", "env_ok", 60, "环境已创建"),
    ("create image server success", "image", 70, "图像服务已启动"),
    ("create dds success", "dds", 80, "DDS 已连接（域 1）"),
    ("create controller success", "ctrl", 90, "控制器已创建"),
    ("start controller success", "running", 100, "运行中"),
]
SIM_API_READY = "[sim_api] listening"
ERRORS = ("Failed to create environment", "program exception", "Traceback (most recent call last)",
          "Failed to create dds", "Failed to create image server", "action provider creation failed",
          "Error: ", "does not match task")


class SimService:
    def __init__(self, jobs: JobManager):
        self.jobs = jobs
        self.job: Optional[Job] = None
        self.phase, self.progress, self.phase_label = "idle", 0, "未运行"
        self.errors: list = []
        self.api: SimApiClient | None = None  # simulation API of the running simulator (--sim_api)
        self.api_ready = False
        self.port_conflict = None  # {port, purpose, holders, seq} when the simulator failed on a port in use
        self._conflict_seq = 0
        # start() runs in a worker thread per request: without the lock two requests arriving together both pass
        # the "already running" check, both launch a simulator and the second replaces self.job - the first one
        # keeps running unseen (stop() does not reach it, it holds the image port, it halves the frame rate).
        self._start_lock = threading.Lock()

    def _running_sims(self) -> list:
        """Simulator jobs of this launcher that are still running (normally at most self.job)."""
        return [j for j in list(self.jobs.jobs.values()) if j.kind == "sim" and j.running]

    # ------------------------------------------------------------------ log parsing
    def _on_line(self, job: Job, line: Optional[str]):
        if job is not self.job:
            return
        if line is None:
            if job.stop_requested or job.returncode == 0:
                self.phase, self.phase_label = "stopped", "已停止"
            else:
                self.phase, self.phase_label = "failed", f"异常退出（返回码 {job.returncode}）"
            return
        if SIM_API_READY in line:
            self.api_ready = True
        port = ports.parse_in_use(line)
        if port is not None and self.port_conflict is None:
            self._conflict_seq += 1
            api_port = int(self.api.addr.rsplit(":", 1)[1]) if self.api is not None else None
            purpose = dict(ports.sim_ports(api_port)).get(port, "")
            self.port_conflict = {"port": port, "purpose": purpose, "holders": ports.holders(port),
                                  "seq": self._conflict_seq}
        for key, phase, prog, label in PHASES:
            if key in line:
                self.phase, self.progress, self.phase_label = phase, prog, label
        if any(e in line for e in ERRORS) and len(self.errors) < 20:
            self.errors.append(line.strip())

    # ------------------------------------------------------------------ control
    def start(self, task_id: str, opts: dict, remember: bool = True) -> dict:
        """remember: store the options as the UI defaults + history (UI launches only, not agents / SDK)."""
        if not self._start_lock.acquire(blocking=False):
            raise RuntimeError("仿真正在启动中，请勿重复点击")
        try:
            return self._start(task_id, opts, remember)
        finally:
            self._start_lock.release()

    def _start(self, task_id: str, opts: dict, remember: bool) -> dict:
        running = self._running_sims()
        if running:
            j = running[0]
            what = "正在停止" if j.stop_requested else "在运行"
            raise RuntimeError(f"已有仿真{what}（{j.meta.get('task')}，PID {j.pid}），请等它退出后再启动")
        ext = external_sims()
        if ext:
            raise RuntimeError("检测到其它终端启动的仿真进程（PID " + ", ".join(str(p["pid"]) for p in ext)
                               + "），它们与新仿真共用 DDS 域 1 和图像端口，请先关闭")
        if catalog.find(task_id) is None:
            raise ValueError(f"未注册的任务: {task_id}")
        settings = load_settings()
        python = settings["python"]
        # the launcher's own camera calibration setting is passed as --camera_calib; this process's
        # UNITREE_CAMERA_CALIB holds the previous launch's choice (for the camera model), e.g. another robot's default
        cmd_opts = opts if opts.get("camera_calib") or not _ENV_CAMERA_CALIB else {**opts, "camera_calib": _ENV_CAMERA_CALIB}
        argv, env = catalog.build_command(task_id, cmd_opts, python)
        env = {**env, "UNITREE_CAMERA_CALIB": None}
        info = catalog.find(task_id)
        busy = ports.check(self._argv_api_port(argv))
        if busy:  # the simulator would exit with "Address already in use": say who holds the port instead
            who = "; ".join(f"{c['port']}（{c['purpose']}）被 " + ", ".join(
                f"{h['name']} PID {h['pid']}" + ("（遗留图像服务，可结束）" if h["can_kill"] else "") for h in c["holders"])
                            for c in busy)
            raise ApiError("RESOURCE_EXHAUSTED", f"端口被占用，未启动仿真：{who}", {"port_conflict": busy})
        self.errors = []
        self.port_conflict = None
        if self.api is not None:
            # close() waits for the client's lock, which a request to the previous (stopped) simulator may hold
            # until its timeout - up to a minute in which this start request would hang without any feedback
            old = self.api
            threading.Thread(target=old.close, daemon=True, name="sim-api-close").start()
        self.api, self.api_ready = None, False
        if "--sim_api" in argv:
            self.api = SimApiClient(int(argv[argv.index("--sim_api_port") + 1]))
        self.phase, self.progress, self.phase_label = "starting", 5, "启动 Isaac Sim ..."
        self.job = self.jobs.start("sim", task_id, argv, env=env, on_line=self._on_line,
                                   meta={"task": task_id, "robot": info["robot"], "end_effector": info["end_effector"],
                                         "options": opts, "command": catalog.command_string(argv, env)})
        # the launcher's camera model (launcher/camera_model.py: camera_info / locate_point for agents) must read the
        # calibration file the simulator builds its cameras from: the same choice as sim_main.py (complete file for the
        # robot, else the default of its family in calib/)
        requested = str(opts.get("camera_calib") or "").strip() or _ENV_CAMERA_CALIB
        cc = _calib_module()
        calib, _msg = cc.resolve_calib_path(info["robot"], requested or None)
        cc.set_calibration_path(calib)
        if remember:  # options + history of the UI
            hist = [h for h in settings.get("history", []) if h.get("task") != task_id]
            hist.insert(0, {"task": task_id, "options": opts, "time": time.time()})
            update_settings({"launch": opts, "history": hist[:12]})
        return self.status()

    @staticmethod
    def _argv_api_port(argv: list):
        return int(argv[argv.index("--sim_api_port") + 1]) if "--sim_api_port" in argv else None

    def api_port(self, opts: dict):
        """Simulation API port the launch options would use (None: no --sim_api)."""
        if opts.get("sim_api", True) is False:
            return None
        return int(opts.get("sim_api_port") or catalog.SIM_API_PORT)

    def port_check(self, opts: dict) -> list:
        """Occupied simulator ports now (the running simulator's own ports count as its own)."""
        return ports.check(self.api_port(opts), ports.own_pids_of(self.job))

    def stop(self) -> dict:
        running = self._running_sims()
        for j in running:
            j.stop()
        if running:
            self.phase_label = "正在停止 ..."
        return self.status()

    def dds_iface(self) -> str:
        """DDS interface of the running simulator ("" = chosen by the SDK): the DDS worker must use the same one."""
        j = self.job
        if not (j and j.running):
            return ""
        return str(((j.meta or {}).get("options") or {}).get("dds_iface") or "").strip()

    def status(self) -> dict:
        j = self.job
        return {
            "running": bool(j and j.running),
            "job": j.info() if j else None,
            "task": j.meta.get("task") if j else None,
            "robot": j.meta.get("robot") if j else None,
            "end_effector": j.meta.get("end_effector") if j else None,
            "command": j.meta.get("command") if j else None,
            "phase": self.phase,
            "progress": self.progress,
            "phase_label": self.phase_label,
            "errors": self.errors[-5:],
            "uptime": (time.time() - j.started) if j and j.running else None,
            "sim_api": bool(self.api) and self.api_ready and bool(j and j.running),
            "external": external_sims(),
            "port_conflict": self.port_conflict,
        }

    def sim_api(self) -> SimApiClient:
        """Client of the running simulator's API; ApiError if there is none."""
        if not (self.job and self.job.running):
            raise ApiError("INVALID_SIM_STATE", "没有运行的仿真（用 launch_sim 启动）")
        if self.job.stop_requested:
            raise ApiError("INVALID_SIM_STATE", "仿真正在停止")
        if self.api is None:
            raise ApiError("UNSUPPORTED_CAPABILITY", "这个仿真没有开启仿真控制接口（启动选项“仿真控制接口”/ --sim_api）")
        if not self.api_ready:
            raise ApiError("INVALID_SIM_STATE", "仿真还在启动，控制接口尚未就绪（wait_sim_ready）")
        return self.api

    def log(self, since: int = 0) -> dict:
        if self.job is None:
            return {"lines": [], "first": 0, "next": 0, "job": None}
        return {**self.job.log(since), "job": self.job.id}


def stop_external(pids: list) -> list:
    """SIGINT to sim_main.py processes not started here (only pids that external_sims() reports)."""
    import signal

    allowed = {p["pid"] for p in external_sims()}
    done = []
    for pid in pids:
        pid = int(pid)
        if pid not in allowed:
            raise ValueError(f"PID {pid} 不是外部仿真进程")
        os.kill(pid, signal.SIGINT)
        done.append(pid)
    return done


def external_sims() -> list:
    """sim_main.py processes not started by this launcher."""
    try:
        import psutil
    except ImportError:
        return []
    own = os.getpid()
    out = []
    for p in psutil.process_iter(["pid", "cmdline", "ppid"]):
        try:
            cmd = p.info["cmdline"] or []
            if any(c.endswith("sim_main.py") for c in cmd) and "python" in os.path.basename(cmd[0]):
                anc = {a.pid for a in p.parents()}
                if own not in anc:
                    out.append({"pid": p.info["pid"], "cmd": " ".join(cmd)[:300]})
        except Exception:
            continue
    return out
