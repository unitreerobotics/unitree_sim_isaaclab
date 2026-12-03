# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Paths and persisted settings of the launcher."""

from __future__ import annotations

import copy
import json
import os
import sys
import threading

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WEB_DIR = os.path.join(REPO, "launcher", "web")
DATA_DIR = os.path.join(REPO, "data", "launcher")  # data/ is git-ignored
RECORDINGS_DIR = os.path.join(DATA_DIR, "recordings")
CONFIG_DIR = os.path.join(os.path.expanduser("~"), ".config", "unitree_sim_launcher")
SETTINGS_FILE = os.path.join(CONFIG_DIR, "settings.json")

# DDS domains: the simulator always uses domain 1 (dds/dds_master.py: ChannelFactoryInitialize(1)), the real robots
# domain 0 (unitree_sdk2 default) on the network interface wired to the robot.
SIM_DOMAIN = 1
REAL_DOMAIN = 0

DEFAULT_SETTINGS = {
    # interpreter that runs sim_main.py / the tools: always the one running the launcher (the Isaac Lab environment it
    # was started from), never a remembered path - a remembered one would keep using an old environment
    "python": sys.executable,
    "launch": {  # last used launch options (pre-filled in the UI)
        "device": "cpu",
        "display": "window",  # window | stream (--no_render + WebRTC livestream)
        "public_ip": "127.0.0.1",
        "view_camera": "auto",
        "lighting": "camera",  # camera (Isaac Sim's Camera Light) | stage (the scene's lights), sim_main --lighting
        "render_fps": 30,
        "step_hz": 100,
        "camera_calib": "",
        "cameras": ["front_camera", "front_right_camera", "left_wrist_camera", "right_wrist_camera"],
        "sim_align": "on",  # on | off: real-robot alignment of the wheeled robots (robots/sysid, UNITREE_SIM_ALIGN)
        "mode": "teleop",  # teleop | replay | generate
        "file_path": "",
        "generate_data_dir": "./data",
        "rerun_log": False,
        "modify_light": False,
        "modify_camera": False,
        "extra_args": "",
        "sim_api": True,  # sim_main.py --sim_api (pause / step / reset with seed / state for agents and the SDK)
        "sim_api_mode": "realtime",  # realtime | stepped
        # network interface of the simulator's DDS (domain 1): "" = chosen by the SDK (a real NIC: other machines can
        # reach the simulator, but a pulled cable / changed address cuts it), "lo" = this machine only (robust)
        "dds_iface": "",
    },
    "history": [],  # recent launches [{task, options, time}]
    "task_overrides": {},  # task id -> {robot, end_effector, hand_flag}: choice made in the UI (launcher/catalog.py)
    "real": {  # real robot connection
        "interface": "",
        "robot": "g1d",
        "end_effector": "dex1",
        "image_host": "",  # image server (teleimager) of the real robot
    },
    "agent": {
        "allow_real_control": False,  # agents may drive the real base / lift (never the joints)
        "real_max_linear": 0.2,  # [m/s] caps for agent commands on the real robot
        "real_max_angular": 0.4,  # [rad/s]
        "real_max_duration": 3.0,  # [s] per command
    },
}

_lock = threading.Lock()


def _merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def load_settings() -> dict:
    with _lock:
        try:
            with open(SETTINGS_FILE) as f:
                return {**_merge(DEFAULT_SETTINGS, json.load(f)), "python": sys.executable}
        except (OSError, ValueError):
            return copy.deepcopy(DEFAULT_SETTINGS)


def save_settings(settings: dict) -> dict:
    merged = _merge(DEFAULT_SETTINGS, settings)
    with _lock:
        stored = {k: v for k, v in merged.items() if k != "python"}
        os.makedirs(CONFIG_DIR, exist_ok=True)
        tmp = SETTINGS_FILE + ".tmp"
        with open(tmp, "w") as f:
            json.dump(stored, f, indent=2, ensure_ascii=False)
        os.replace(tmp, SETTINGS_FILE)
    return merged


def update_settings(patch: dict) -> dict:
    return save_settings(_merge(load_settings(), patch))


def replace_setting(key: str, value) -> dict:
    """Set a top-level entry as a whole (update_settings merges dicts, so removed keys would stay)."""
    settings = load_settings()
    settings[key] = value
    return save_settings(settings)
