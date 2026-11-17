# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Create tasks from a scene USD + robots / end effectors (front end of tools/create_usd_task.py)."""

from __future__ import annotations

import ast
import json
import os
import re

from launcher.config import REPO, load_settings
from launcher.jobs import Job, JobManager

TOOL = os.path.join(REPO, "tools", "create_usd_task.py")
NAME_RE = re.compile(r"^[A-Za-z][A-Za-z0-9-]{1,40}$")


def profiles() -> dict:
    """PROFILES of tools/create_usd_task.py (robot-end effector keys usable in a USD task).

    Parsed instead of imported: the tool imports pxr (tools/usd_task/analyze.py)."""
    tree = ast.parse(open(TOOL, encoding="utf-8").read())
    out = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) == "PROFILES":
            for k, v in zip(node.value.keys, node.value.values):
                kw = {a.arg: a.value.value for a in v.keywords if isinstance(a.value, ast.Constant)}
                ee = k.value.split("-", 1)[1]
                out[k.value] = {"robot": kw.get("robot_type"), "end_effector": ee, "suffix": kw.get("suffix")}
    return out


def _argv(params: dict, action: str) -> list:
    usd = os.path.expanduser(str(params.get("usd") or "").strip())
    if not usd or not os.path.isfile(usd):
        raise ValueError(f"场景 USD 文件不存在: {usd or '(未选择)'}")
    if not usd.lower().endswith((".usd", ".usda", ".usdc", ".usdz")):
        raise ValueError("场景文件必须是 .usd / .usda / .usdc / .usdz")
    robots = params.get("robots") or []
    valid = profiles()
    bad = [r for r in robots if r not in valid]
    if not robots or bad:
        raise ValueError("请至少选择一个机器人+末端组合" + (f"（未知: {', '.join(bad)}）" if bad else ""))
    argv = [load_settings()["python"], "-u", TOOL, "--usd", usd, "--robots", ",".join(robots)]
    name = (params.get("name") or "").strip()
    if name:
        if not NAME_RE.match(name):
            raise ValueError("任务名只能包含字母、数字和 -，以字母开头（例如 Kitchen 或 Warehouse-Shelf）")
        argv += ["--name", name]
    pose = params.get("pose")
    if pose and params.get("pose_mode") == "manual":
        try:
            x, y, yaw = (float(pose[k]) for k in ("x", "y", "yaw"))
        except (KeyError, TypeError, ValueError):
            raise ValueError("手动位姿需要 x、y、yaw 三个数字")
        argv += ["--robot-pose", f"{x},{y},{yaw}"]
    if params.get("dome_light") not in (None, ""):
        argv += ["--dome-light", str(float(params["dome_light"]))]
    if action == "analyze":
        argv.append("--dry-run")
    else:
        if params.get("force"):
            argv.append("--force")
        if params.get("check"):
            argv.append("--check")
    return argv


def start(jobs: JobManager, params: dict, action: str) -> Job:
    """action: analyze (--dry-run, writes nothing) | generate."""
    argv = _argv(params, action)
    title = ("分析 " if action == "analyze" else "生成任务 ") + os.path.basename(params["usd"])

    def on_line(job: Job, line):
        if line and line.startswith("RESULT_JSON "):
            try:
                job.meta["result"] = json.loads(line[len("RESULT_JSON "):])
            except ValueError:
                pass
        elif line and line.lstrip().startswith("Isaac-") and line.rstrip().endswith(":"):
            job.meta.setdefault("checks", {})[line.strip()[:-1]] = []
            job.meta["_cur"] = line.strip()[:-1]
        elif line and job.meta.get("_cur") and line.startswith("    "):
            job.meta["checks"][job.meta["_cur"]].append(line.strip())

    return jobs.start("task", title, argv, on_line=on_line, meta={"action": action, "params": params})


def list_scenes() -> list:
    """Scenes imported before (assets/scenes/<name>/scene_isaaclab.usda)."""
    root = os.path.join(REPO, "assets", "scenes")
    out = []
    if os.path.isdir(root):
        for d in sorted(os.listdir(root)):
            w = os.path.join(root, d, "scene_isaaclab.usda")
            if os.path.isfile(w):
                out.append({"name": d, "path": os.path.relpath(w, REPO)})
    return out


# ------------------------------------------------------------------------------------------------ file browser
def browse(path: str, exts: tuple = (), dirs_only: bool = False) -> dict:
    """Directory listing for the file pickers of the UI (local machine)."""
    path = os.path.abspath(os.path.expanduser(path or REPO))
    if os.path.isfile(path):
        path = os.path.dirname(path)
    if not os.path.isdir(path):
        path = REPO
    entries = []
    try:
        names = sorted(os.listdir(path), key=lambda n: n.lower())
    except OSError as e:
        return {"path": path, "parent": os.path.dirname(path), "entries": [], "error": str(e)}
    for n in names:
        if n.startswith("."):
            continue
        full = os.path.join(path, n)
        if os.path.isdir(full):
            entries.append({"name": n, "dir": True})
        elif not dirs_only and (not exts or n.lower().endswith(exts)):
            try:
                size = os.path.getsize(full)
            except OSError:
                size = 0
            entries.append({"name": n, "dir": False, "size": size})
    shortcuts = [{"label": "项目", "path": REPO}, {"label": "主目录", "path": os.path.expanduser("~")},
                 {"label": "assets", "path": os.path.join(REPO, "assets")}]
    return {"path": path, "parent": os.path.dirname(path), "entries": entries[:2000], "shortcuts": shortcuts}
