# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""The simulator process (one at a time: all simulators share DDS domain 1 and the image server ports)."""

from __future__ import annotations

import os
import time
from typing import Optional

from launcher import catalog
from launcher.config import load_settings, update_settings
from launcher.errors import ApiError
from launcher.jobs import Job, JobManager
from launcher.sim_api_client import SimApiClient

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
        for key, phase, prog, label in PHASES:
            if key in line:
                self.phase, self.progress, self.phase_label = phase, prog, label
        if any(e in line for e in ERRORS) and len(self.errors) < 20:
            self.errors.append(line.strip())

    # ------------------------------------------------------------------ control
    def start(self, task_id: str, opts: dict, remember: bool = True) -> dict:
        """remember: store the options as the UI defaults + history (UI launches only, not agents / SDK)."""
        if self.job is not None and self.job.running:
            raise RuntimeError(f"已有仿真在运行（{self.job.meta.get('task')}），请先停止")
        ext = external_sims()
        if ext:
            raise RuntimeError("检测到其它终端启动的仿真进程（PID " + ", ".join(str(p["pid"]) for p in ext)
                               + "），它们与新仿真共用 DDS 域 1 和图像端口，请先关闭")
        if catalog.find(task_id) is None:
            raise ValueError(f"未注册的任务: {task_id}")
        settings = load_settings()
        python = settings["python"]
        argv, env = catalog.build_command(task_id, opts, python)
        info = catalog.find(task_id)
        self.errors = []
        if self.api is not None:
            self.api.close()
        self.api, self.api_ready = None, False
        if "--sim_api" in argv:
            self.api = SimApiClient(int(argv[argv.index("--sim_api_port") + 1]))
        self.phase, self.progress, self.phase_label = "starting", 5, "启动 Isaac Sim ..."
        self.job = self.jobs.start("sim", task_id, argv, env=env, on_line=self._on_line,
                                   meta={"task": task_id, "robot": info["robot"], "end_effector": info["end_effector"],
                                         "options": opts, "command": catalog.command_string(argv, env)})
        if remember:  # options + history of the UI
            hist = [h for h in settings.get("history", []) if h.get("task") != task_id]
            hist.insert(0, {"task": task_id, "options": opts, "time": time.time()})
            update_settings({"launch": opts, "history": hist[:12]})
        return self.status()

    def stop(self) -> dict:
        if self.job is not None and self.job.running:
            self.job.stop()
            self.phase_label = "正在停止 ..."
        return self.status()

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
        }

    def sim_api(self) -> SimApiClient:
        """Client of the running simulator's API; ApiError if there is none."""
        if not (self.job and self.job.running):
            raise ApiError("INVALID_SIM_STATE", "没有运行的仿真（用 launch_sim 启动）")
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
