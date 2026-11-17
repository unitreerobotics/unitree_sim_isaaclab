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
    "python": sys.executable,  # interpreter that runs sim_main.py / the tools (the Isaac Lab environment)
    "launch": {  # last used launch options (pre-filled in the UI)
        "device": "cpu",
        "display": "window",  # window | stream (--no_render + WebRTC livestream)
        "public_ip": "127.0.0.1",
        "view_camera": "auto",
        "render_fps": 30,
        "step_hz": 100,
        "camera_calib": "",
        "cameras": ["front_camera", "front_right_camera", "left_wrist_camera", "right_wrist_camera"],
        "r1a7d_gear": "low",
        "mode": "teleop",  # teleop | replay | generate
        "file_path": "",
        "generate_data_dir": "./data",
        "rerun_log": False,
        "modify_light": False,
        "modify_camera": False,
        "extra_args": "",
        "sim_api": True,  # sim_main.py --sim_api (pause / step / reset with seed / state for agents and the SDK)
        "sim_api_mode": "realtime",  # realtime | stepped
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
                return _merge(DEFAULT_SETTINGS, json.load(f))
        except (OSError, ValueError):
            return copy.deepcopy(DEFAULT_SETTINGS)


def save_settings(settings: dict) -> dict:
    merged = _merge(DEFAULT_SETTINGS, settings)
    with _lock:
        os.makedirs(CONFIG_DIR, exist_ok=True)
        tmp = SETTINGS_FILE + ".tmp"
        with open(tmp, "w") as f:
            json.dump(merged, f, indent=2, ensure_ascii=False)
        os.replace(tmp, SETTINGS_FILE)
    return merged


def update_settings(patch: dict) -> dict:
    return save_settings(_merge(load_settings(), patch))


def replace_setting(key: str, value) -> dict:
    """Set a top-level entry as a whole (update_settings merges dicts, so removed keys would stay)."""
    settings = load_settings()
    settings[key] = value
    return save_settings(settings)
