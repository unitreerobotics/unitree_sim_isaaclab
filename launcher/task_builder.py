# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Create tasks from a scene USD + robots / end effectors (front end of tools/create_usd_task.py)."""

from __future__ import annotations

import ast
import hashlib
import json
import os
import re
import threading
import time

from launcher.config import DATA_DIR, REPO, load_settings
from launcher.jobs import Job, JobManager

TOOL = os.path.join(REPO, "tools", "create_usd_task.py")
TOPVIEW_TOOL = os.path.join(REPO, "tools", "usd_task", "topview.py")
TOPVIEW_DIR = os.path.join(DATA_DIR, "topview")  # served at /topview/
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


def _light_args(params: dict) -> list:
    """dome_light: intensity ("" / None: automatic, 0: none); dome_color: [r, g, b] 0..1 or "#rrggbb";
    scene_lights: intensity factor of the scene's own lights (0: off); ambient_light: renderer ambient light
    ("" / None: renderer default 1.0); robot_metallic: keep the metallic robot finish."""
    argv = []
    try:
        if params.get("dome_light") not in (None, ""):
            dome = float(params["dome_light"])
            if dome < 0:
                raise ValueError
            argv += ["--dome-light", f"{dome:g}"]
        for key, flag in (("scene_lights", "--scene-lights"), ("ambient_light", "--ambient-light")):
            if params.get(key) not in (None, ""):
                v = float(params[key])
                if v < 0:
                    raise ValueError
                argv += [flag, f"{v:g}"]
    except (TypeError, ValueError):
        raise ValueError("穹顶光强度、场景灯光倍数和环境光强度必须是不小于 0 的数字")
    if params.get("robot_metallic"):
        argv.append("--robot-metallic")
    color = params.get("dome_color")
    if color not in (None, ""):
        if isinstance(color, str) and re.fullmatch(r"#[0-9a-fA-F]{6}", color.strip()):
            color = [int(color.strip()[i:i + 2], 16) / 255 for i in (1, 3, 5)]
        try:
            rgb = [float(c) for c in color]
            if len(rgb) != 3 or not all(0 <= c <= 1 for c in rgb):
                raise ValueError
        except (TypeError, ValueError):
            raise ValueError("穹顶光颜色应为 #rrggbb 或 [r, g, b]（0–1）")
        argv += ["--dome-color", ",".join(f"{c:.3f}" for c in rgb)]
    return argv


def _usd(params: dict) -> str:
    usd = os.path.expanduser(str(params.get("usd") or "").strip())
    if not usd or not os.path.isfile(usd):
        raise ValueError(f"场景 USD 文件不存在: {usd or '(未选择)'}")
    if not usd.lower().endswith((".usd", ".usda", ".usdc", ".usdz")):
        raise ValueError("场景文件必须是 .usd / .usda / .usdc / .usdz")
    return os.path.abspath(usd)


def _poses_arg(poses, robots) -> list:
    """Per robot poses of the scene picker: {key: {x, y, yaw [deg], joint_pos}} -> --robot-poses JSON."""
    if not poses:
        return []
    if not isinstance(poses, dict):
        raise ValueError("poses 应为 {机器人: {x, y, yaw, joint_pos}}")
    clean = {}
    try:
        for key, v in poses.items():
            if key not in robots:
                continue
            p = {"x": float(v["x"]), "y": float(v["y"]), "yaw": float(v.get("yaw", 0.0))}
            if v.get("joint_pos"):
                p["joint_pos"] = {str(j): float(q) for j, q in v["joint_pos"].items()}
            clean[key] = p
    except (KeyError, TypeError, ValueError, AttributeError):
        raise ValueError("机器人位姿需要 x、y、yaw 三个数字（joint_pos 可选）")
    return ["--robot-poses", json.dumps(clean)] if clean else []


def _argv(params: dict, action: str) -> list:
    usd = _usd(params)
    robots = params.get("robots") or []
    valid = profiles()
    bad = [r for r in robots if r not in valid]
    if not robots or bad:
        raise ValueError("请至少选择一个机器人+末端组合" + (f"（未知: {', '.join(bad)}）" if bad else ""))
    argv = [load_settings()["python"], "-u", TOOL, "--usd", usd, "--robots", ",".join(robots)]
    name = str(params.get("name") or "").strip()
    if not name:
        raise ValueError("请填写任务名（必填，例如 Kitchen 或 Warehouse-Shelf）")
    if not NAME_RE.match(name):
        raise ValueError("任务名只能包含字母、数字和 -，以字母开头，长度 2–41（例如 Kitchen 或 Warehouse-Shelf）")
    argv += ["--name", name]
    pose = params.get("pose")
    if pose and params.get("pose_mode") == "manual":
        try:
            x, y, yaw = (float(pose[k]) for k in ("x", "y", "yaw"))
        except (KeyError, TypeError, ValueError):
            raise ValueError("手动位姿需要 x、y、yaw 三个数字")
        argv += ["--robot-pose", f"{x},{y},{yaw}"]
    if params.get("pose_mode") == "manual":
        argv += _poses_arg(params.get("poses"), robots)
    argv += _light_args(params)
    if action == "analyze":
        argv.append("--dry-run")
    else:
        if params.get("force"):
            argv.append("--force")
        if params.get("check"):
            argv.append("--check")
        if params.get("scene_check") is False:  # default: the scene physics check of the first task
            argv.append("--no-scene-check")
        elif params.get("scene_repair") is False:  # default: other physics settings are tried when props do not rest
            argv.append("--no-scene-repair")
        if params.get("allow_download"):  # confirmed on the page: download the network sub-assets
            argv.append("--allow-download")
    return argv


_start_lock = threading.Lock()


def running_build(jobs: JobManager):
    """The analysis / task generation in progress (at most one), or None."""
    return next((j for j in list(jobs.jobs.values()) if j.kind == "task" and j.running), None)


def start(jobs: JobManager, params: dict, action: str) -> Job:
    """action: analyze (--dry-run, writes nothing) | generate.

    One at a time: two generations of the same scene write the same files (scene copy, task package, registry)."""
    argv = _argv(params, action)
    title = ("分析 " if action == "analyze" else "生成任务 ") + os.path.basename(params["usd"])
    with _start_lock:  # each request runs in its own thread: check + start atomically
        cur = running_build(jobs)
        if cur is not None:
            raise RuntimeError(f"“{cur.title}”还在进行中（{(cur.meta.get('stage') or {}).get('label', '启动中')}），"
                               "请等它结束或先停止")
        return jobs.start("task", title, argv, on_line=_on_line,
                          meta={"action": action, "params": params,
                                "stage": {"key": "start", "label": "启动生成脚本（加载 USD 库）", "pct": 2}})


def _on_line(job: Job, line):
    if line and line.startswith("STAGE_JSON "):
        try:
            job.meta["stage"] = json.loads(line[len("STAGE_JSON "):])
        except ValueError:
            pass
    elif line and line.startswith("RESULT_JSON "):
        try:
            # several lines: the generated tasks, then what the scene repair / collider trials found - one result
            job.meta["result"] = {**(job.meta.get("result") or {}), **json.loads(line[len("RESULT_JSON "):])}
        except ValueError:
            pass
    elif line and line.startswith(("REMOTE_JSON ", "REMOTE_DONE_JSON ")):  # network sub-assets (tools/usd_task/remote.py)
        key, _, data = line.partition(" ")
        try:
            job.meta["remote" if key == "REMOTE_JSON" else "remote_done"] = json.loads(data)
        except ValueError:
            pass
    elif line and line.lstrip().startswith("Isaac-") and line.rstrip().endswith(":"):
        job.meta.setdefault("checks", {})[line.strip()[:-1]] = []
        job.meta["_cur"] = line.strip()[:-1]
    elif line and job.meta.get("_cur") and line.startswith("    "):
        job.meta["checks"][job.meta["_cur"]].append(line.strip())


# ------------------------------------------------------------------------------------------------ scene top view
def topview_key(usd: str) -> str:
    """Cache key: the USD file and the tool version (its file)."""
    st, tool = os.stat(usd), os.stat(TOPVIEW_TOOL)
    return hashlib.sha1(f"{usd}:{st.st_mtime_ns}:{st.st_size}:{tool.st_mtime_ns}".encode()).hexdigest()[:16]


def topview(jobs: JobManager, params: dict) -> dict:
    """Top view + recommended robot poses of a scene USD (tools/usd_task/topview.py), cached in data/launcher/topview.

    Returns {"ready": True, "url", "meta"} or {"ready": False, "job"} (poll the job, then call again)."""
    usd = _usd(params)
    key = topview_key(usd)
    out = os.path.join(TOPVIEW_DIR, key)
    meta = os.path.join(out, "meta.json")
    if os.path.isfile(meta) and not params.get("refresh"):
        with open(meta) as f:
            return {"ready": True, "key": key, "url": f"/topview/{key}/", "meta": json.load(f)}
    for j in jobs.jobs.values():  # the same view is being made
        if j.kind == "topview" and j.running and j.meta.get("key") == key:
            return {"ready": False, "key": key, "job": j.id}
    argv = [load_settings()["python"], "-u", TOPVIEW_TOOL, "--usd", usd, "--out", out]
    job = jobs.start("topview", "场景俯视图 " + os.path.basename(usd), argv, meta={"key": key, "usd": usd})
    return {"ready": False, "key": key, "job": job.id}


def topview_wait(jobs: JobManager, params: dict, timeout: float = 300.0) -> dict:
    """topview() and wait for it (agents)."""
    r = topview(jobs, params)
    t0 = time.time()
    while not r["ready"]:
        job = jobs.get(r["job"])
        if job is None or (not job.running and job.returncode != 0):
            raise RuntimeError("场景俯视图生成失败: " + " | ".join(job.tail(5) if job else []))
        if time.time() - t0 > timeout:
            raise TimeoutError("场景俯视图生成超时")
        time.sleep(0.5)
        if not job.running:
            r = topview(jobs, {**params, "refresh": False})
    return r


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
