#!/usr/bin/env python3
# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""MCP server (stdio) for agents: exposes the launcher's tools (launcher/agent_tools.py) to Claude Code and other MCP
clients. It forwards every call to the running launcher's HTTP API and starts the launcher (without browser) when
it is not running, so the UI and the agent always see the same simulation / DDS connection.

    claude mcp add unitree-sim -- /path/to/python /path/to/unitree_sim_isaaclab/launcher/mcp_server.py

Only the Python standard library is used (JSON-RPC 2.0 over stdin / stdout, MCP protocol 2024-11-05).
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROTOCOL = "2024-11-05"


EMPTY_LISTS = {"resources/list": "resources", "resources/templates/list": "resourceTemplates", "prompts/list": "prompts"}

INSTRUCTIONS = (
    "Unitree robots in the Isaac Lab simulation (DDS domain 1) and on the real robot (DDS domain 0), through the "
    "launcher. Every tool result has a one-line `summary`; errors carry a code and say what to change.\n"
    "START: list_tasks -> launch_sim (option dds_iface: 'lo' keeps the simulator's DDS on this machine) -> "
    "wait_sim_ready (the first start takes minutes; repeat it while it says still starting).\n"
    "SEE: get_camera_image(info=true) gives the image together with the camera geometry; locate_point turns pixels "
    "into a 3D point of the robot base frame (two eyes of the head camera, or the wrist camera from two gripper "
    "positions). The head camera finds things (1 - 2 cm at 0.5 m), the wrist camera measures them for a grasp. "
    "scene_get_objects / sim_get_state are simulator ground truth - not available on a real robot.\n"
    "MOVE THE BODY: before any base motion the surroundings are measured, not assumed: locate_point gives the "
    "obstacles (head stereo pair, base frame), check_base_clearance says how far the base may go and whether it "
    "may turn (the body outline comes from the robot's URDF). Then drive_base (distance / heading, closed loop) "
    "with the same `obstacles`: it cuts "
    "a forward drive short of them (`clipped`) and does not start a turn that would sweep one (`blocked`). Without "
    "obstacles nothing is checked and `blocked` only reports contact. A cut or blocked drive is `reached: false`: "
    "look again. Unmeasured space is not known to be free. move_base is a timed velocity (also the lift); "
    "set_joint_positions moves the waist. Hold the arms with move_ee before driving.\n"
    "MOVE THE ARMS: get_ee_pose -> check_reach (which candidate poses are reachable at this lift / waist: choose "
    "the approach direction with it, nothing moves) -> move_ee (asynchronous like a ROS 2 action; wait=true "
    "blocks) -> set_gripper. One motion command at a time, and look at its result (and at an image) before the "
    "next: a refused or aborted command means the robot is not where the next command assumes. Whether a pose is "
    "reachable depends on the lift height and the waist pitch; the arm's path between two poses is not a straight "
    "line, so retreat upwards out of containers before moving sideways and keep the hand's orientation between "
    "approach, grasp and lift where possible.\n"
    "GRASP (parallel gripper): open -> a standoff point 8 - 10 cm back along the approach axis -> measure the "
    "object with the wrist camera -> descend along the approach axis with the object's centre at the pad centre "
    "(get_ee_pose: tcp.gripper) -> set_gripper close: `holding` and the measured width tell whether something is "
    "between the fingers -> lift straight up before moving sideways.\n"
    "UNDO: reset_sim(kind='object') puts the movable things of the scene back and leaves the robot where it is; "
    "emergency_stop stops every command stream."
)


def log(*a):
    print("[unitree-sim mcp]", *a, file=sys.stderr, flush=True)


class Launcher:
    def __init__(self, url: str, token: str | None, autostart: bool):
        self.url, self.token, self.autostart = url.rstrip("/"), token, autostart
        self.proc = None

    def _req(self, method: str, path: str, body=None, timeout=600):
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(self.url + path, data=data, method=method,
                                     headers={"Content-Type": "application/json",
                                              **({"X-Token": self.token} if self.token else {})})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())

    def request(self, method, path, body=None, timeout=600):
        try:
            return self._req(method, path, body, timeout)
        except urllib.error.HTTPError as e:
            try:
                return json.loads(e.read().decode())
            except ValueError:
                return {"ok": False, "error": f"HTTP {e.code}"}
        except (urllib.error.URLError, ConnectionError):
            if not self.autostart:
                raise RuntimeError(f"launcher not running at {self.url} (start: python launcher.py)")
            self.start()
            return self._req(method, path, body, timeout)

    def start(self):
        port = self.url.rsplit(":", 1)[-1].split("/")[0]
        log(f"starting the launcher on port {port}")
        self.proc = subprocess.Popen([sys.executable, os.path.join(REPO, "launcher.py"), "--no-browser", "--port", port],
                                     cwd=REPO, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                     start_new_session=True)
        t0 = time.time()
        while time.time() - t0 < 30:
            try:
                self._req("GET", "/api/agent/tools", timeout=2)
                return
            except Exception:
                time.sleep(0.5)
        raise RuntimeError("the launcher did not start (run python launcher.py to see why)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8090")
    ap.add_argument("--token", default=os.environ.get("UNITREE_LAUNCHER_TOKEN"))
    ap.add_argument("--no-autostart", action="store_true")
    a = ap.parse_args()
    L = Launcher(a.url, a.token, not a.no_autostart)

    def send(obj):
        sys.stdout.write(json.dumps(obj, ensure_ascii=False) + "\n")
        sys.stdout.flush()

    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except ValueError:
            send({"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "parse error"}})
            continue
        mid, method, params = msg.get("id"), msg.get("method"), msg.get("params") or {}
        if mid is None:  # notification (notifications/initialized, cancelled, ...)
            continue
        try:
            if method == "initialize":
                result = {"protocolVersion": params.get("protocolVersion") or PROTOCOL,
                          "capabilities": {"tools": {"listChanged": False}},
                          "serverInfo": {"name": "unitree-sim", "version": "1.1.0"},
                          "instructions": INSTRUCTIONS}
            elif method == "ping":
                result = {}
            elif method in EMPTY_LISTS:  # asked by some clients although the capability is not announced
                result = {EMPTY_LISTS[method]: []}
            elif method == "logging/setLevel":
                result = {}
            elif method == "tools/list":
                r = L.request("GET", "/api/agent/tools", timeout=30)
                if not r.get("ok"):
                    raise RuntimeError(r.get("error"))
                result = {"tools": [{"name": t["name"], "description": t["description"],
                                     "inputSchema": t["inputSchema"]} for t in r["data"]]}
            elif method == "tools/call":
                try:
                    r = L.request("POST", "/api/agent/call", {"name": params.get("name"),
                                                              "arguments": params.get("arguments") or {}, "source": "mcp"})
                except (RuntimeError, OSError) as e:  # launcher down or not answering: a tool error the model can read
                    r = {"ok": False, "code": "LAUNCHER_UNREACHABLE", "error": str(e)}
                if not r.get("ok"):
                    rid = f" (request_id {r['request_id']})" if r.get("request_id") else ""
                    result = {"content": [{"type": "text", "text": f"Error [{r.get('code') or 'BACKEND_ERROR'}]: "
                                                                   f"{r.get('error')}{rid}"}],
                              "isError": True}
                else:
                    data = r.get("data") or {}
                    content = []
                    if isinstance(data, dict) and data.get("image_base64"):
                        content.append({"type": "image", "data": data.pop("image_base64"),
                                        "mimeType": data.get("mime", "image/jpeg")})
                    content.insert(0, {"type": "text", "text": json.dumps(data, ensure_ascii=False, indent=1)})
                    result = {"content": content, "isError": False}
            else:
                send({"jsonrpc": "2.0", "id": mid, "error": {"code": -32601, "message": f"unknown method {method}"}})
                continue
            send({"jsonrpc": "2.0", "id": mid, "result": result})
        except Exception as e:
            send({"jsonrpc": "2.0", "id": mid, "error": {"code": -32000, "message": str(e)}})


if __name__ == "__main__":
    main()
