# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Python SDK of the Unitree Sim Launcher (standard library only; copy it anywhere).

Every method calls the launcher's tool API (``POST /api/agent/call``), the same tools the MCP server exposes, so
scripts, agents and the web UI share one simulation and one error model.

    from launcher.client import UnitreeSim, SimError

    sim = UnitreeSim()                                   # http://127.0.0.1:8090 (python launcher.py)
    sim.launch("Isaac-PickPlace-Cylinder-G1D-Dex1-Joint")  # waits until it runs
    sim.control("stepped")                               # advance only on request
    sim.reset(seed=7)                                    # reproducible object placement
    r = sim.step(100, targets={"left_shoulder_pitch_joint": -0.6})
    print(r["reward_sum"], r["state"]["objects"])
    sim.stop()

Errors raise ``SimError`` with ``.code`` (INVALID_ARGUMENT, NOT_FOUND, UNSUPPORTED_CAPABILITY, INVALID_SIM_STATE,
CONTROL_CONFLICT, TIMEOUT, BACKEND_ERROR, PERMISSION_DENIED, RESOURCE_EXHAUSTED) and ``.request_id``.
"""

from __future__ import annotations

import base64
import json
import os
import urllib.error
import urllib.request
from typing import Any, Dict, Iterable, Optional


class SimError(Exception):
    def __init__(self, code: str, message: str, request_id: Optional[str] = None):
        super().__init__(f"[{code}] {message}")
        self.code, self.message, self.request_id = code, message, request_id


class UnitreeSim:
    def __init__(self, url: str = "http://127.0.0.1:8090", token: Optional[str] = None, timeout: float = 900.0):
        self.url = url.rstrip("/")
        self.token = token or os.environ.get("UNITREE_LAUNCHER_TOKEN")
        self.timeout = timeout

    # ------------------------------------------------------------------ transport
    def call(self, tool: str, **arguments) -> Dict[str, Any]:
        """Call any launcher tool (see tools())."""
        body = {"name": tool, "arguments": {k: v for k, v in arguments.items() if v is not None}, "source": "sdk"}
        return self._request("POST", "/api/agent/call", body)

    def tools(self) -> list:
        return self._request("GET", "/api/agent/tools")

    def _request(self, method: str, path: str, body=None):
        data = json.dumps(body).encode() if body is not None else None
        headers = {"Content-Type": "application/json", **({"X-Token": self.token} if self.token else {})}
        req = urllib.request.Request(self.url + path, data=data, method=method, headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                reply = json.loads(r.read().decode())
        except urllib.error.HTTPError as e:
            try:
                reply = json.loads(e.read().decode())
            except ValueError:
                raise SimError("BACKEND_ERROR", f"HTTP {e.code}")
        except urllib.error.URLError as e:
            raise SimError("BACKEND_ERROR", f"launcher not reachable at {self.url} (python launcher.py): {e.reason}")
        if not reply.get("ok"):
            raise SimError(reply.get("code") or "BACKEND_ERROR", reply.get("error") or "failed", reply.get("request_id"))
        return reply.get("data")

    # ------------------------------------------------------------------ simulation lifecycle
    def tasks(self, robot: Optional[str] = None, end_effector: Optional[str] = None, query: Optional[str] = None) -> list:
        return self.call("list_tasks", robot=robot, end_effector=end_effector, query=query)["tasks"]

    def launch(self, task: str, wait: bool = True, timeout: float = 600.0, **options) -> dict:
        """Start a task (options as in the UI, e.g. display="stream", sim_api_mode="stepped")."""
        r = self.call("launch_sim", task=task, options=options or None)
        if wait:
            r = self.call("wait_sim_ready", timeout=timeout)
            if r["status"]["phase"] != "running":
                raise SimError("BACKEND_ERROR", f"simulation did not start: {r['status']['phase_label']}\n"
                                                + "\n".join(r.get("log", [])[-15:]))
        return r

    def stop(self) -> dict:
        return self.call("stop_sim")

    def status(self) -> dict:
        return self.call("sim_status")

    # ------------------------------------------------------------------ simulation API (sim_main.py --sim_api)
    def manifest(self) -> dict:
        return self.call("sim_get_manifest")

    def state(self, fields: Optional[Iterable[str]] = None) -> dict:
        return self.call("sim_get_state", fields=list(fields) if fields else None)

    def control(self, action: str) -> dict:
        """pause | resume | stepped | realtime | status"""
        return self.call("sim_control", action=action)

    def step(self, n: int = 1, targets: Optional[Dict[str, float]] = None, until_done: bool = False) -> dict:
        return self.call("sim_step", n=n, targets=targets, until_done=until_done)

    def set_joint_targets(self, targets: Optional[Dict[str, float]] = None, clear: bool = False) -> dict:
        return self.call("sim_set_joint_targets", targets=targets, clear=clear)

    def reset(self, seed: Optional[int] = None, kind: str = "all") -> dict:
        return self.call("reset_sim", kind=kind, seed=seed)

    def episode(self) -> dict:
        return self.call("experiment_get_episode")

    def objects(self) -> dict:
        return self.call("scene_get_objects")["objects"]

    def reward(self) -> dict:
        return self.call("task_get_reward")

    # ------------------------------------------------------------------ DDS side (sim or real robot)
    def robot_state(self, target: str = "sim") -> dict:
        return self.call("get_robot_state", target=target)

    def camera(self, camera: str = "head", target: str = "sim") -> bytes:
        """JPEG bytes of a camera frame."""
        return base64.b64decode(self.call("get_camera_image", target=target, camera=camera)["image_base64"])

    def move_base(self, linear: float = 0.0, angular: float = 0.0, lift: float = 0.0, duration: float = 1.0,
                  target: str = "sim") -> dict:
        return self.call("move_base", target=target, linear=linear, angular=angular, lift=lift, duration=duration)

    def emergency_stop(self) -> dict:
        return self.call("emergency_stop")


if __name__ == "__main__":  # quick check: python launcher/client.py
    s = UnitreeSim()
    print(json.dumps(s.status(), ensure_ascii=False, indent=1)[:1500])
