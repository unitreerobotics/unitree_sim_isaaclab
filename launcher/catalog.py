# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Task catalog: every registered task with its robot / end effector / scene, and the sim_main.py command.

Tasks: the project's gym registry (launcher/task_registry.py imports ``tasks`` like sim_main.py does, without
starting Isaac Sim). Until it is available (first start, files changed) a static scan of the source is used: the
packages tasks/__init__.py imports (import_packages: every sub-package whose name has no blacklisted part, plus
the ones imported explicitly), their ``gym.register(id=...)`` calls and the loop of tasks/r17a_tasks.

Robot (sim_main.py --robot_type) and end effector (its DDS switch) of a task, first match:

1. ``"unitree": {"robot_type": ..., "end_effector": ..., ["hand_flag": ...]}`` in the gym.register kwargs;
2. the task name ``Isaac-<scene>-<robot>-<end effector>[-Table|-Column]-Joint|Wholebody``: the robot tag is a
   --robot_type of sim_main.py (any case) or an alias of launcher/robot_profiles.py (H12-27dof -> h1_2); the end
   effector's switch is --enable_<end effector>_dds of sim_main.py if it exists (aliases: O6 -> linkerhand,
   Dex2_5 -> none);
3. a choice made once in the UI (settings "task_overrides").

So a new task, robot (added to --robot_type of sim_main.py) or end effector (--enable_<x>_dds) needs no launcher
change; launcher/robot_profiles.py only adds names, motor labels and the mobile base / calibration details.
"""

from __future__ import annotations

import ast
import os
import re
import shlex
import time

from launcher.config import REPO, load_settings
from launcher.robot_profiles import END_EFFECTORS, ROBOTS, TASK_TAG_TO_EE, TASK_TAG_TO_ROBOT, get_end_effector, get_robot
from launcher.task_registry import REGISTRY

TASKS_DIR = os.path.join(REPO, "tasks")
IMG_DIR = os.path.join(REPO, "img", "tasks")
SIM_MAIN = os.path.join(REPO, "sim_main.py")
IMPORT_BLACKLIST = ("utils", ".mdp", "pick_place")  # tasks/__init__.py: _BLACKLIST_PKGS (substrings)

SCENE_LABELS = {
    "PickPlace-Cylinder": "抓放圆柱",
    "PickPlace-RedBlock": "抓放红方块",
    "Stack-RgyBlock": "堆叠红黄绿方块",
    "Pick-Redblock-Into-Drawer": "红方块放入抽屉",
    "Move-Cylinder": "移动圆柱（行走）",
}
SIM_API_PORT = 55570  # sim_main.py --sim_api_port default
DEFAULT_CAMERAS = ("front_camera", "front_right_camera", "left_wrist_camera", "right_wrist_camera")  # sim_main.py default
MOUNT_LABELS = {"Table": "桌面安装", "Column": "立柱安装"}


def _literal_str(node):
    return node.value if isinstance(node, ast.Constant) and isinstance(node.value, str) else None


def _register_ids(path: str) -> list:
    """Task ids of the gym.register(id="...") calls of a file."""
    try:
        tree = ast.parse(open(path, encoding="utf-8").read())
    except (OSError, SyntaxError):
        return []
    ids = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "attr", getattr(node.func, "id", None)) == "register":
            for kw in node.keywords:
                if kw.arg == "id" and _literal_str(kw.value):
                    ids.append(kw.value.value)
    return ids


def _imported_modules(init_path: str) -> list:
    """Sub-modules imported by ``from . import a, b`` in a package __init__."""
    try:
        tree = ast.parse(open(init_path, encoding="utf-8").read())
    except (OSError, SyntaxError):
        return []
    mods = []
    for node in tree.body:
        if isinstance(node, ast.ImportFrom) and node.level == 1:
            if node.module is None:
                mods += [a.name for a in node.names]
            else:
                mods.append(node.module.split(".")[0])
    return mods


def _r17a_ids() -> list:
    """Ids of tasks/r17a_tasks/r17a_env_cfg.py (registered in a loop)."""
    path = os.path.join(TASKS_DIR, "r17a_tasks", "r17a_env_cfg.py")
    mounts_path = os.path.join(TASKS_DIR, "common_config", "r17a_robot_configs.py")
    try:
        tree = ast.parse(open(path, encoding="utf-8").read())
        mtree = ast.parse(open(mounts_path, encoding="utf-8").read())
    except (OSError, SyntaxError):
        return []
    tasks, hands, mounts = {}, [], ["table", "column"]
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            if name == "TASKS" and isinstance(node.value, ast.Dict):
                for k, v in zip(node.value.keys, node.value.values):
                    if _literal_str(k) and isinstance(v, ast.Tuple) and len(v.elts) > 2:
                        tasks[k.value] = _literal_str(v.elts[2])
            elif name == "HANDS" and isinstance(node.value, ast.Dict):
                hands = [v.value for v in node.value.values if _literal_str(v)]
    for node in mtree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) == "R17A_MOUNTS":
            try:
                mounts = list(ast.literal_eval(node.value))
            except ValueError:
                pass
    ids = []
    for task, default in tasks.items():
        for tag in hands:
            ids.append(f"Isaac-{task}-R17A-{tag}-Joint")
            for m in mounts:
                ids.append(f"Isaac-{task}-R17A-{tag}-{m.title()}-Joint")
    return ids


def _blacklisted(dotted: str) -> bool:
    return any(b in dotted for b in IMPORT_BLACKLIST)


_SRC: dict = {}  # task id -> directory of the package that registers it (static scan)


def _task_dir(task_id: str, cfg: str | None) -> str | None:
    """Directory of a task's code: the env cfg module's package (registry) or the registering package (static scan)."""
    if cfg and ":" in cfg:
        path = os.path.join(REPO, *cfg.split(":")[0].split(".")) + ".py"
        if os.path.isfile(path):
            return os.path.dirname(path)
    return _SRC.get(task_id)


def created_time(task_id: str, cfg: str | None) -> float:
    """When a task was created: the oldest modification time of the .py files of its package (editing a file later
    does not move it; a regenerated task gets new files). 0 when unknown."""
    d = _task_dir(task_id, cfg)
    if not d or not os.path.isdir(d):
        return 0.0
    times = [os.path.getmtime(os.path.join(d, f)) for f in os.listdir(d) if f.endswith(".py")]
    return min(times) if times else 0.0


def scan_task_ids() -> list:
    """Static scan (fallback while the registry is not available), following tasks/__init__.py: import_packages
    imports every package below tasks/ whose dotted name has no blacklisted part; a package also imports the
    sub-packages listed in its __init__.py (blacklisted or not)."""
    ids, seen_pkgs = [], set()

    def visit(pkg_dir: str, dotted: str, explicit: bool):
        init = os.path.join(pkg_dir, "__init__.py")
        if dotted in seen_pkgs or not os.path.isfile(init) or (not explicit and _blacklisted(dotted)):
            return
        seen_pkgs.add(dotted)
        for i in _register_ids(init):
            ids.append(i)
            _SRC.setdefault(i, pkg_dir)
        listed = set(_imported_modules(init))
        for d in sorted(os.listdir(pkg_dir)):
            sub = os.path.join(pkg_dir, d)
            if os.path.isdir(sub) and not d.startswith(("_", ".")):
                visit(sub, f"{dotted}.{d}", d in listed)

    for d in sorted(os.listdir(TASKS_DIR)):
        if os.path.isdir(os.path.join(TASKS_DIR, d)) and not d.startswith(("_", ".")):
            visit(os.path.join(TASKS_DIR, d), f"tasks.{d}", False)
    ids += _r17a_ids()
    seen, out = set(), []
    for i in ids:
        if i not in seen:
            seen.add(i)
            out.append(i)
    return out


# ------------------------------------------------------------------------------------------------ project parameters
_args_cache = {"mtime": None, "data": None}


def sim_main_args() -> dict:
    """``--robot_type`` choices and end effector DDS switches (``--enable_<x>_dds``) of sim_main.py."""
    try:
        mtime = os.path.getmtime(SIM_MAIN)
    except OSError:
        mtime = None
    if _args_cache["mtime"] == mtime and _args_cache["data"]:
        return _args_cache["data"]
    robot_types, flags = [], {}
    try:
        tree = ast.parse(open(SIM_MAIN, encoding="utf-8").read())
    except (OSError, SyntaxError):
        tree = ast.Module(body=[], type_ignores=[])
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "attr", None) == "add_argument" and node.args:
            name = _literal_str(node.args[0])
            if name == "--robot_type":
                for kw in node.keywords:
                    if kw.arg == "choices":
                        try:
                            robot_types = [str(x) for x in ast.literal_eval(kw.value)]
                        except ValueError:
                            pass
            m = re.fullmatch(r"--enable_(\w+)_dds", name or "")
            if m and m.group(1) != "wholebody":
                flags[m.group(1)] = name
    data = {"robot_types": robot_types or list(ROBOTS), "hand_flags": flags}
    _args_cache.update(mtime=mtime, data=data)
    return data


def robot_types() -> list:
    return sim_main_args()["robot_types"]


def _task_re():
    """Task name pattern; robot tags = --robot_type values of sim_main.py + aliases of robot_profiles.py."""
    tags = {t.lower(): r for t, r in TASK_TAG_TO_ROBOT.items()}
    for rt in robot_types():
        tags.setdefault(rt.lower(), rt)
    alt = "|".join(re.escape(t) for t in sorted(tags, key=len, reverse=True))
    rx = re.compile(rf"^Isaac-(?P<scene>.+)-(?P<robot>{alt})-(?P<ee>[A-Za-z0-9_]+)"
                    rf"(?:-(?P<mount>Table|Column))?-(?P<kind>Joint|Wholebody)$", re.IGNORECASE)
    return rx, tags


def hand_flag(ee: str | None):
    """DDS switch of an end effector: robot_profiles.py (O6 -> --enable_linkerhand_dds, Dex2_5 -> none), else
    --enable_<ee>_dds of sim_main.py if it exists, else none."""
    if not ee:
        return None
    if ee in END_EFFECTORS:
        return END_EFFECTORS[ee]["flag"]
    return sim_main_args()["hand_flags"].get(ee)


def end_effector_choices(tasks=None) -> dict:
    """End effectors selectable in the UI: key -> {label, flag}. Known ones (robot_profiles.py), the ones of the
    tasks, and one per --enable_<x>_dds of sim_main.py that no known end effector uses."""
    out = {}
    for k in END_EFFECTORS:
        out[k] = {"label": END_EFFECTORS[k]["label"], "flag": hand_flag(k)}
    for t in tasks or []:
        if t.get("end_effector") and t["end_effector"] not in out:
            out[t["end_effector"]] = {"label": get_end_effector(t["end_effector"])["label"], "flag": hand_flag(t["end_effector"])}
    used = {v["flag"] for v in out.values()}
    for k, flag in sim_main_args()["hand_flags"].items():
        if flag not in used and k not in out:
            out[k] = {"label": k, "flag": flag}
    return out


def _image(task_id: str, mount: str | None):
    for cand in (task_id, task_id.replace(f"-{mount}-", "-") if mount else None):
        path = os.path.join(IMG_DIR, cand + ".jpg") if cand else None
        if path and os.path.isfile(path):  # ?v=: a replaced image (e.g. rendered by a task check) is reloaded
            return f"/img/tasks/{cand}.jpg?v={int(os.path.getmtime(path))}"
    return None


def describe(task_id: str, meta: dict | None = None, cfg: str | None = None, override: dict | None = None,
             _rx=None) -> dict:
    """Robot / end effector / scene of a task (robot None: not recognised, a choice in the UI is needed)."""
    rx, tags = _rx or _task_re()
    m = rx.match(task_id)
    out = {"id": task_id, "cfg": cfg, "robot": None, "end_effector": None, "hand_flag": None, "resolved_by": None,
           "mount": None, "mount_label": None, "wholebody": "Wholebody" in task_id}
    if m:
        scene, mount = m.group("scene"), m.group("mount")
        ee_tag = m.group("ee")
        ee = TASK_TAG_TO_EE.get(ee_tag) or next((v for k, v in TASK_TAG_TO_EE.items() if k.lower() == ee_tag.lower()),
                                                ee_tag.lower())
        out.update(robot=tags[m.group("robot").lower()], end_effector=ee, hand_flag=hand_flag(ee), resolved_by="name",
                   mount=mount.lower() if mount else None, mount_label=MOUNT_LABELS.get(mount.title()) if mount else None,
                   wholebody=m.group("kind").lower() == "wholebody")
    else:
        scene, mount = re.sub(r"^Isaac-|-(Joint|Wholebody)$", "", task_id), None
    if meta and meta.get("robot_type"):
        ee = meta.get("end_effector") or out["end_effector"]
        out.update(robot=str(meta["robot_type"]), end_effector=ee, resolved_by="metadata",
                   hand_flag=meta["hand_flag"] if "hand_flag" in meta else hand_flag(ee))
    # automatic result (kept when the UI overrides it, so the UI can show / restore it)
    out["auto"] = {"robot": out["robot"], "end_effector": out["end_effector"], "hand_flag": out["hand_flag"],
                   "by": out["resolved_by"]}
    if override and override.get("robot"):
        ee = override.get("end_effector") or None
        out.update(robot=override["robot"], end_effector=ee,
                   hand_flag=override["hand_flag"] if "hand_flag" in override else hand_flag(ee),
                   resolved_by="override")
        out["hand_flag"] = out["hand_flag"] or None
    if meta and meta.get("scene_label"):
        out["scene_label"] = str(meta["scene_label"])
    out.update(scene=scene, scene_label=out.get("scene_label") or SCENE_LABELS.get(scene, scene),
               image=_image(task_id, mount))
    out["created"] = round(created_time(task_id, cfg), 1)
    out["needs_choice"] = out["robot"] is None
    out["unsupported_robot"] = out["robot"] is not None and out["robot"] not in robot_types()
    return out


_cache = {"t": 0.0, "tasks": [], "hidden": [], "source": None}
HIDDEN_PREFIX = "Isaac-Calib-"  # static scan (no metadata): hidden by name


def catalog(refresh: bool = False) -> list:
    """All tasks (rebuilt every 2 s: new / generated tasks appear without restarting the launcher)."""
    if refresh or time.time() - _cache["t"] > 2.0:
        reg = REGISTRY.current()
        if reg and reg.get("ok"):
            entries, source = [(t["id"], t.get("meta") or {}, t.get("cfg")) for t in reg["tasks"]], "registry"
        else:
            entries, source = [(i, {}, None) for i in scan_task_ids()], "static"
        overrides = load_settings().get("task_overrides") or {}
        rx = _task_re()
        tasks, hidden = [], []
        builtin_scenes = set(SCENE_LABELS)
        for i, meta, cfg in entries:
            t = describe(i, meta, cfg, overrides.get(i), _rx=rx)
            t["custom_scene"] = t["scene"] not in builtin_scenes
            # hidden tasks (e.g. the calibration environments, tasks/calib_tasks) are started from their own page
            (hidden if (meta or {}).get("hidden") or i.startswith(HIDDEN_PREFIX) else tasks).append(t)
        _cache.update(t=time.time(), tasks=tasks, hidden=hidden, source=source)
    return _cache["tasks"]


def calib_task(robot: str, end_effector: str | None) -> dict | None:
    """The empty calibration environment of a robot / end effector (tasks/calib_tasks), None if there is none."""
    catalog()
    cands = [t for t in _cache["hidden"] if t["id"].startswith("Isaac-Calib-") and t["robot"] == robot]
    return next((t for t in cands if t["end_effector"] == end_effector), cands[0] if cands else None)


def invalidate():
    """Rebuild the catalog at the next access (e.g. after a choice in the UI)."""
    _cache["t"] = 0.0


def find(task_id: str) -> dict | None:
    return next((t for t in catalog() + _cache["hidden"] if t["id"] == task_id), None)


# ------------------------------------------------------------------------------------------------ command
def build_command(task_id: str, opts: dict, python: str) -> tuple[list, dict]:
    """sim_main.py argv and extra environment variables for a task and the launch options of the UI."""
    info = find(task_id) or describe(task_id)
    robot = info.get("robot")
    if robot is None:
        raise ValueError(f"无法识别任务 {task_id} 的机器人类型：请在右侧选择机器人类型和末端执行器开关")
    if robot not in robot_types():
        raise ValueError(f"sim_main.py 不支持 --robot_type {robot}（可选: {', '.join(robot_types())}）")
    argv = [python, "-u", SIM_MAIN, "--device", opts.get("device") or "cpu", "--task", task_id, "--robot_type", robot]
    if info.get("hand_flag"):
        argv.append(info["hand_flag"])
    if opts.get("display") == "stream":
        argv += ["--no_render", "--public_ip", str(opts.get("public_ip") or "127.0.0.1")]
    if (opts.get("lighting") or "camera") == "stage":  # default: Camera Light (sim_main --lighting camera)
        argv += ["--lighting", "stage"]
    vc = opts.get("view_camera") or "auto"
    if vc != "auto":
        argv += ["--view_camera", vc]
    try:
        fps = float(opts.get("render_fps") or 30)
        if fps != 30:
            argv += ["--render_fps", f"{fps:g}"]
    except (TypeError, ValueError):
        raise ValueError("渲染帧率必须是数字")
    try:
        hz = int(opts.get("step_hz") or 100)
        if hz != 100:
            argv += ["--step_hz", str(hz)]
    except (TypeError, ValueError):
        raise ValueError("控制频率必须是整数")
    if opts.get("camera_calib"):
        argv += ["--camera_calib", os.path.expanduser(opts["camera_calib"])]
    cams = opts.get("cameras")
    if cams is not None and set(cams) != set(DEFAULT_CAMERAS):
        argv += ["--camera_include", ",".join(cams) if cams else "none"]
    mode = opts.get("mode") or "teleop"
    if mode in ("replay", "generate"):
        if not opts.get("file_path"):
            raise ValueError("回放 / 数据生成需要选择数据目录")
        argv += ["--replay_data", "--file_path", os.path.expanduser(opts["file_path"])]
        if mode == "generate":
            argv += ["--generate_data", "--generate_data_dir", opts.get("generate_data_dir") or "./data"]
            for f in ("rerun_log", "modify_light", "modify_camera"):
                if opts.get(f):
                    argv.append("--" + f)
    if opts.get("sim_api", True) and mode == "teleop":  # simulation API for agents / SDK (sim_api/server.py)
        argv += ["--sim_api", "--sim_api_port", str(int(opts.get("sim_api_port") or SIM_API_PORT))]
        if opts.get("sim_api_mode") == "stepped":
            argv += ["--sim_api_mode", "stepped"]
    extra = (opts.get("extra_args") or "").strip()
    if extra:
        argv += shlex.split(extra)
    env = {}
    if robot in ("g1d", "h2d", "r1a7d") and opts.get("sim_align") == "off":  # robots/sysid/__init__.py
        env["UNITREE_SIM_ALIGN"] = "0"
    if (opts.get("dds_iface") or "").strip():  # the simulator's DDS on this interface (dds/dds_master.py), e.g. lo
        env["UNITREE_SIM_DDS_IFACE"] = str(opts["dds_iface"]).strip()
    if opts.get("calib_lift") is not None:  # calibration environment: lift height of the real robot (tasks/calib_tasks)
        env["UNITREE_CALIB_LIFT"] = f"{float(opts['calib_lift']):.3f}"
    return argv, env


def command_string(argv: list, env: dict) -> str:
    """Shell form of the command (python path shortened, relative to the repository)."""
    parts = ["python"] + [os.path.relpath(a, REPO) if a.startswith(REPO + os.sep) else a for a in argv[1:] if a != "-u"]
    pre = " ".join(f"{k}={v}" for k, v in env.items() if v is not None)
    return (pre + " " if pre else "") + " ".join(shlex.quote(p) for p in parts)


def summary() -> dict:
    tasks = catalog()
    args = sim_main_args()
    keys = list(dict.fromkeys(list(ROBOTS) + args["robot_types"] + [t["robot"] for t in tasks if t["robot"]]))
    robots = {}
    for k in keys:
        v = get_robot(k)
        ees = list(dict.fromkeys(v["end_effectors"] + [t["end_effector"] for t in tasks
                                                       if t["robot"] == k and t["end_effector"]]))
        robots[k] = {"label": v["label"], "desc": v["desc"], "end_effectors": ees, "mobile": v["mobile"],
                     "generic": bool(v.get("generic")), "supported": k in args["robot_types"],
                     "count": sum(1 for t in tasks if t["robot"] == k)}
    ee_keys = list(dict.fromkeys(list(END_EFFECTORS) + [t["end_effector"] for t in tasks if t["end_effector"]]))
    return {
        "tasks": tasks,
        "hidden_tasks": _cache["hidden"],  # not in the task list (calibration environments)
        "robots": robots,
        "end_effectors": {**{k: {"label": get_end_effector(k)["label"], "flag": hand_flag(k)} for k in ee_keys},
                          **end_effector_choices(tasks)},
        "scenes": {s: SCENE_LABELS.get(s, s) for s in dict.fromkeys(t["scene"] for t in tasks)},
        "robot_types": args["robot_types"],
        "hand_flags": args["hand_flags"],
        "registry": {**REGISTRY.status(), "source": _cache["source"]},
        "unresolved": sum(1 for t in tasks if t["needs_choice"] or t["unsupported_robot"]),
    }
