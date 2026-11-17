# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Print the project's registered tasks as JSON (run by launcher/task_registry.py in the Isaac Lab environment).

``import tasks`` registers every task exactly as sim_main.py does (tasks/__init__.py -> import_packages, loops such as
tasks/r17a_tasks, generated tasks in tasks/usd_tasks); it does not start Isaac Sim (~5 s). Output: one line
``REGISTRY_JSON {"ok": true, "tasks": [{"id", "cfg", "meta"}]}`` or ``{"ok": false, "error": "<traceback>"}``.

``meta`` is the optional ``"unitree"`` entry of the gym.register kwargs, e.g.

    gym.register(id="Isaac-Kitchen-G1D-Dex1-Joint", entry_point="isaaclab.envs:ManagerBasedRLEnv",
                 kwargs={"env_cfg_entry_point": ..., "unitree": {"robot_type": "g1d", "end_effector": "dex1"}})

(ManagerBasedRLEnv ignores extra kwargs, like Isaac Lab's own ``*_cfg_entry_point`` keys.)
"""

import contextlib
import io
import json
import os
import sys
import traceback

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
os.chdir(REPO)
os.environ.setdefault("PROJECT_ROOT", REPO)


def main():
    log = io.StringIO()
    try:
        with contextlib.redirect_stdout(log):  # task modules print while they are imported
            import gymnasium as gym

            import tasks  # noqa: F401
        out = []
        for tid, spec in gym.registry.items():
            kw = spec.kwargs or {}
            ep = kw.get("env_cfg_entry_point")
            if ep is None:
                continue
            path = ep if isinstance(ep, str) else f"{getattr(ep, '__module__', '?')}:{getattr(ep, '__qualname__', '?')}"
            if not path.startswith("tasks."):
                continue  # Isaac Lab's own tasks
            meta = kw.get("unitree")
            out.append({"id": tid, "cfg": path, "meta": meta if isinstance(meta, dict) else {}})
        print("REGISTRY_JSON " + json.dumps({"ok": True, "tasks": out}), flush=True)
    except BaseException:
        print("REGISTRY_JSON " + json.dumps({"ok": False, "error": traceback.format_exc()[-4000:]}), flush=True)


if __name__ == "__main__":
    main()
    os._exit(0)  # do not wait for threads started by imported modules
