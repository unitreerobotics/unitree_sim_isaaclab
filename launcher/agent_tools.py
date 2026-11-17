# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Tools for agents: the same functions the UI uses, with JSON schemas. Served at ``POST /api/agent/call`` and as an
MCP server (launcher/mcp_server.py).

Real robot (DDS domain 0): agents can read its state and camera images. Driving its base / lift needs the setting
"allow agents to drive the real robot" (off by default, Agent page) and is capped in speed and duration; joint
commands are never sent to the real robot.
"""

from __future__ import annotations

import base64
import collections
import json
import time
import uuid

from launcher import calib, catalog, task_builder
from launcher import camera as cammod
from launcher import robot_profiles as P
from launcher.config import load_settings
from launcher.dds_link import list_recordings
from launcher.errors import ApiError, classify


class AgentTools:
    def __init__(self, services):
        self.s = services  # launcher.server.Services: jobs, sim, link
        self.log = collections.deque(maxlen=200)
        self.tools = {}
        self._define()

    # ------------------------------------------------------------------ helpers
    def _ensure_link(self, robot: str | None = None, ee: str | None = None):
        """DDS worker for the running simulator's robot (keeps a configured real-robot interface)."""
        link = self.s.link
        st = self.s.sim.status()
        robot = robot or st.get("robot") or (link.config or {}).get("robot")
        ee = ee if ee is not None else (st.get("end_effector") if st.get("robot") == robot else None)
        if robot is None:
            raise RuntimeError("没有运行的仿真，也没有指定 robot")
        cfg = link.config or {}
        if link.connected and cfg.get("robot") == robot and (ee is None or cfg.get("end_effector") == ee):
            return link
        real = load_settings()["real"]
        iface = cfg.get("real_iface") or (real.get("interface") if real.get("robot") == robot else "")
        link.connect(robot, ee if ee is not None else cfg.get("end_effector", ""), real_iface=iface or "",
                     gear=(st.get("job") or {}).get("meta", {}).get("options", {}).get("r1a7d_gear", "low"))
        time.sleep(0.6)  # first snapshot
        return link

    def _side(self, target: str) -> dict:
        snap = (self.s.link.snapshot or {}).get("sides", {})
        if target not in snap:
            raise RuntimeError("未连接" + ("真机（在“真机校准”页选择网卡并连接）" if target == "real" else "仿真"))
        return snap[target]

    def _motor_index(self, robot: str, key) -> int:
        if isinstance(key, int) or str(key).isdigit():
            return int(key)
        for i, n in P.get_robot(robot)["motors"].items():
            if n == key:
                return i
        raise ValueError(f"未知关节 {key}；可用: {', '.join(P.get_robot(robot)['motors'].values())}")

    # ------------------------------------------------------------------ tool definitions
    def _define(self):
        T = self._tool
        T("list_tasks", "List simulation tasks, optionally filtered by robot (g129, h1_2, g1d, r1a7d, r17a, h2d), "
          "end effector (dex1, dex3, inspire, dex2_5, o6) or a text query.",
          {"robot": {"type": "string"}, "end_effector": {"type": "string"}, "query": {"type": "string"}},
          self.list_tasks)
        T("launch_sim", "Start the Isaac Sim simulation of a task (one at a time). Returns at once; use wait_sim_ready. "
          "options: device (cpu|cuda), display (window|stream), view_camera, render_fps, cameras (list), mode "
          "(teleop|replay|generate), file_path.",
          {"task": {"type": "string"}, "options": {"type": "object"}}, self.launch_sim, required=["task"])
        T("wait_sim_ready", "Wait until the simulation runs (or failed). First start can take minutes.",
          {"timeout": {"type": "number", "default": 300}}, self.wait_sim_ready)
        T("stop_sim", "Stop the running simulation.", {}, self.stop_sim)
        T("sim_status", "Status of the simulation (phase, task, errors) and the last log lines.",
          {"lines": {"type": "integer", "default": 20}}, self.sim_status)
        T("get_robot_state", "Joint positions (by name), base velocity / odometry / lift height and hand states of "
          "the simulated (target=sim, DDS domain 1) or real robot (target=real, DDS domain 0).",
          {"target": {"type": "string", "enum": ["sim", "real"], "default": "sim"}}, self.get_robot_state)
        T("get_camera_image", "JPEG image of a camera (head, left_wrist, right_wrist) of the simulation or the real "
          "robot (its image server address is set on the calibration page).",
          {"target": {"type": "string", "enum": ["sim", "real"], "default": "sim"},
           "camera": {"type": "string", "enum": list(cammod.CAMERAS), "default": "head"}}, self.get_camera_image)
        T("reset_sim", "Reset the simulation: kind=object (task objects) or all (robot and objects). With `seed` the "
          "whole episode is reset with that seed (reproducible object placement; needs the simulation API).",
          {"kind": {"type": "string", "enum": ["object", "all"], "default": "object"},
           "seed": {"type": "integer"}}, self.reset_sim)
        T("move_base", "Drive the mobile base / lift (G1-D, R1-A7-D) for `duration` s: linear [m/s], angular "
          "[rad/s], lift [-1..1]. target=real only if the user allowed it on the Agent page (capped).",
          {"target": {"type": "string", "enum": ["sim", "real"], "default": "sim"},
           "linear": {"type": "number", "default": 0}, "angular": {"type": "number", "default": 0},
           "lift": {"type": "number", "default": 0}, "duration": {"type": "number", "default": 1.0},
           "force": {"type": "boolean", "default": False,
                     "description": "send even if another program (teleoperation) publishes base commands"}},
          self.move_base)
        T("set_joint_positions", "Move joints of the SIMULATED robot to positions [rad] over `duration` s; other "
          "joints hold. Keys: joint names (see get_robot_state) or motor indices. Not available for the real robot.",
          {"positions": {"type": "object"}, "duration": {"type": "number", "default": 1.5},
           "force": {"type": "boolean", "default": False}},
          self.set_joint_positions, required=["positions"])
        # ---- simulation API (in the simulator process, sim_main.py --sim_api)
        T("sim_get_manifest", "Capabilities of the running simulation, from its configuration: articulation joints "
          "(names, limits, defaults), action space, cameras (size, intrinsics, mount), reward / termination terms, "
          "scene objects, timing, modes, reproducibility info.", {}, self.sim_get_manifest)
        T("sim_get_state", "Synchronous simulator state: articulation joint positions / velocities by joint name, robot "
          "root pose, object poses (task frame), rewards (step, per term, episode sums), terminations and success.",
          {"fields": {"type": "array", "items": {"type": "string", "enum": ["robot", "objects", "rewards",
                                                                           "terminations"]}}}, self.sim_get_state)
        T("sim_control", "pause / resume the real-time simulation, or switch the mode: stepped (advances only with "
          "sim_step; for reproducible experiments) or realtime (teleoperation / DDS at --step_hz).",
          {"action": {"type": "string", "enum": ["pause", "resume", "stepped", "realtime", "status"]}},
          self.sim_control, required=["action"])
        T("sim_step", "Stepped mode: advance n control steps (step_dt each, see manifest). Optional joint targets [rad] "
          "by articulation joint name (they stay until cleared / reset). until_done stops at a termination. Returns "
          "reward sum, terminations and the state after the steps.",
          {"n": {"type": "integer", "default": 1}, "targets": {"type": "object"},
           "until_done": {"type": "boolean", "default": False}}, self.sim_step)
        T("sim_set_joint_targets", "Stepped mode: set (or clear=true) joint position targets [rad] by articulation joint "
          "name; joints without a target follow DDS / teleoperation.",
          {"targets": {"type": "object"}, "clear": {"type": "boolean", "default": False}}, self.sim_set_joint_targets)
        T("experiment_get_episode", "Episode id, seed, steps, episode reward sums and reproducibility information "
          "(git commit, Isaac Lab version, device).", {}, self.experiment_get_episode)
        T("scene_get_objects", "Poses of the task objects (and their joints, e.g. drawers). Works without the "
          "simulation API too (from the rt/sim_state DDS topic, world frame).", {}, self.scene_get_objects)
        T("task_get_reward", "Current reward (per term and episode sums) and termination / success of the task.", {},
          self.task_get_reward)
        T("emergency_stop", "Stop every command stream of the launcher and send zero base commands.", {},
          self.emergency_stop)
        T("list_recordings", "Sim-to-real calibration recordings.", {}, self.list_recordings)
        T("analyze_recording", "Analyze a recording: base response fit (delay, gain, accel, decel) and joint "
          "errors real vs sim.", {"id": {"type": "string"}}, self.analyze_recording, required=["id"])
        T("create_task_from_usd", "Create simulation tasks from a scene USD and robots (keys like g1d-dex1, "
          "r1a7d-dex2_5, h2d-dex1). pose: {x, y, yaw} (deg) or omit for automatic placement. Returns a job id.",
          {"usd": {"type": "string"}, "robots": {"type": "array", "items": {"type": "string"}},
           "name": {"type": "string"}, "pose": {"type": "object"}, "check": {"type": "boolean", "default": False}},
          self.create_task_from_usd, required=["usd", "robots"])
        T("job_status", "Status and log tail of a background job (task creation / check).",
          {"id": {"type": "string"}, "lines": {"type": "integer", "default": 40}}, self.job_status, required=["id"])

    def _tool(self, name, desc, props, fn, required=None):
        self.tools[name] = {"name": name, "description": desc, "fn": fn,
                            "inputSchema": {"type": "object", "properties": props, "required": required or []}}

    def list(self) -> list:
        return [{k: v for k, v in t.items() if k != "fn"} for t in self.tools.values()]

    def call(self, name: str, args: dict | None, source: str = "agent", request_id: str | None = None) -> dict:
        rid = request_id or uuid.uuid4().hex[:12]
        entry = {"time": time.time(), "tool": name, "args": dict(args or {}), "source": source, "request_id": rid}
        try:
            t = self.tools.get(name)
            if t is None:
                raise ApiError("NOT_FOUND", f"未知工具 {name}")
            args = args or {}
            schema = t["inputSchema"]
            unknown = [k for k in args if k not in schema["properties"]]
            missing = [k for k in schema["required"] if k not in args]
            if unknown or missing:
                raise ApiError("INVALID_ARGUMENT", (f"未知参数 {unknown} " if unknown else "") +
                               (f"缺少参数 {missing}" if missing else ""))
            res = t["fn"](**args)
            entry["ok"] = True
            entry["summary"] = (res.get("summary") if isinstance(res, dict) else None) or "ok"
            if isinstance(res, dict):
                res["request_id"] = rid
            return res
        except Exception as e:
            code, msg, _ = classify(e)
            entry.update(ok=False, code=code, summary=f"{code}: {msg}")
            raise ApiError(code, msg) from e
        finally:
            self.log.append(entry)

    # ------------------------------------------------------------------ implementations
    def list_tasks(self, robot=None, end_effector=None, query=None):
        out = []
        for t in catalog.catalog():
            if robot and t["robot"] != robot or end_effector and t["end_effector"] != end_effector:
                continue
            if query and query.lower() not in (t["id"] + t["scene_label"]).lower():
                continue
            out.append({k: t[k] for k in ("id", "robot", "end_effector", "scene", "scene_label", "mount", "wholebody")})
        return {"tasks": out, "summary": f"{len(out)} tasks"}

    def launch_sim(self, task, options=None):
        opts = {**load_settings()["launch"], **(options or {})}
        st = self.s.sim.start(task, opts, remember=False)  # agents do not change the UI's launch defaults
        return {"status": _brief(st), "summary": f"starting {task}"}

    def wait_sim_ready(self, timeout=300):
        t0 = time.time()
        while time.time() - t0 < float(timeout):
            st = self.s.sim.status()
            # running, and (if enabled) the simulation API listens (logged right after the controller started)
            if st["phase"] == "running" and (self.s.sim.api is None or self.s.sim.api_ready):
                return {"status": {**_brief(st), "sim_api": st.get("sim_api")}, "summary": "running"}
            if not st["running"]:
                return {"status": _brief(st), "log": self.s.sim.job.tail(30) if self.s.sim.job else [],
                        "summary": st["phase_label"]}
            time.sleep(1.0)
        return {"status": _brief(self.s.sim.status()), "summary": "timeout (still starting)"}

    def stop_sim(self):
        return {"status": _brief(self.s.sim.stop()), "summary": "stopping"}

    def sim_status(self, lines=20):
        st = self.s.sim.status()
        return {"status": _brief(st), "log": self.s.sim.job.tail(int(lines)) if self.s.sim.job else [],
                "summary": st["phase_label"]}

    def get_robot_state(self, target="sim"):
        link = self._ensure_link()
        time.sleep(0.25)
        side = self._side(target)
        robot = link.config["robot"]
        out = {"target": target, "robot": robot, "end_effector": link.config.get("end_effector"),
               "dds_domain": side.get("domain"), "task": side.get("task")}
        ls = side.get("lowstate")
        if ls:
            out["joints"] = {P.motor_label(robot, i): ls["q"][i] for i in P.get_robot(robot)["motors"] if i < len(ls["q"])}
        else:
            out["joints"] = None
            out["note"] = "no rt/lowstate received"
        if "base" in side:
            out["base"], out["base_cmd"] = side["base"], side.get("base_cmd")
        out["hands"] = side.get("hands")
        out["topics_hz"] = {k: v["hz"] for k, v in side["topics"].items() if v["hz"]}
        return {**out, "summary": f"{target}: {len(out['joints'] or {})} joints"}

    def get_camera_image(self, target="sim", camera="head"):
        host = "127.0.0.1"
        if target == "real":
            host = load_settings()["real"].get("image_host")
            if not host:
                raise ApiError("INVALID_ARGUMENT", "未设置真机图像服务地址（真机校准页 → 图像服务 IP）")
        jpg = cammod.snapshot(host, camera)
        return {"image_base64": base64.b64encode(jpg).decode(), "mime": "image/jpeg",
                "summary": f"{target} {camera} {len(jpg)} bytes"}

    def reset_sim(self, kind="object", seed=None):
        if seed is not None:
            r = self.s.sim.sim_api().call("reset", seed=int(seed))
            return {**r, "summary": f"reset episode {r['episode']['id']} with seed {seed}"}
        link = self._ensure_link()
        link.call("reset_sim", category="1" if kind == "object" else "2")
        return {"summary": f"reset {kind}"}

    def move_base(self, target="sim", linear=0.0, angular=0.0, lift=0.0, duration=1.0, force=False):
        link = self._ensure_link()
        robot = link.config["robot"]
        if not P.get_robot(robot)["mobile"]:
            raise ApiError("UNSUPPORTED_CAPABILITY", f"{P.get_robot(robot)['label']} 没有移动底盘")
        kw = {}
        if target == "real":
            a = load_settings()["agent"]
            if not a.get("allow_real_control"):
                raise PermissionError("用户未允许 Agent 控制真机（Agent 页 → 允许控制真机底盘）")
            linear = max(-a["real_max_linear"], min(a["real_max_linear"], float(linear)))
            angular = max(-a["real_max_angular"], min(a["real_max_angular"], float(angular)))
            duration = min(float(duration), float(a["real_max_duration"]))
            kw["confirm_real"] = True
        link.call("base", target=target, lin=float(linear), ang=float(angular), lift=float(lift),
                  duration=float(duration), force=bool(force), **kw)
        t0 = time.time()
        while time.time() - t0 < float(duration) + 1.0 and "base" in (link.snapshot or {}).get("activities", {}):
            time.sleep(0.1)
        time.sleep(0.8)  # the published base state lags (dead time, odometry latency / rate)
        side = self._side(target)
        return {"base": side.get("base"), "summary": f"{target} base lin {linear} ang {angular} lift {lift} "
                                                     f"for {duration} s"}

    def set_joint_positions(self, positions, duration=1.5, force=False):
        link = self._ensure_link()
        robot = link.config["robot"]
        q = {str(self._motor_index(robot, k)): float(v) for k, v in positions.items()}
        link.call("set_joints", target="sim", q=q, duration=float(duration), force=bool(force))
        t0 = time.time()
        while time.time() - t0 < float(duration) + 1.0 and "joints" in (link.snapshot or {}).get("activities", {}):
            time.sleep(0.1)
        return {"summary": f"moved {len(q)} joints"}

    def emergency_stop(self):
        if self.s.link.connected:
            self.s.link.call("estop", timeout=5.0)
        return {"summary": "stopped"}

    def list_recordings(self):
        recs = list_recordings()
        return {"recordings": [{k: r.get(k) for k in ("id", "label", "robot", "mode", "duration", "has_real",
                                                      "has_sim", "has_analysis")} for r in recs],
                "summary": f"{len(recs)} recordings"}

    def analyze_recording(self, id):
        r = calib.analyze(id)
        base = r.get("base") or {}
        brief = {ax: {k: a.get(k) for k in ("fitted", "current", "error_current", "error_fitted", "improvement",
                                            "sim_vs_real", "note")}
                 for ax, a in (base.get("axes") or {}).items()}
        joints = [{k: j.get(k) for k in ("name", "bias", "rms", "max", "lag_ms", "track_real", "track_sim")}
                  for j in (r.get("joints") or {}).get("joints", [])]
        return {"base": brief, "base_notes": base.get("notes"), "joints": joints,
                "joint_notes": (r.get("joints") or {}).get("notes"), "summary": f"analyzed {id}"}

    def create_task_from_usd(self, usd, robots, name=None, pose=None, check=False):
        params = {"usd": usd, "robots": robots, "name": name or "", "check": bool(check),
                  "pose_mode": "manual" if pose else "auto", "pose": pose}
        job = task_builder.start(self.s.jobs, params, "generate")
        return {"job": job.id, "summary": f"job {job.id}"}

    # ------------------------------------------------------------------ simulation API
    def sim_get_manifest(self):
        m = self.s.sim.sim_api().call("manifest")
        return {**m, "summary": f"{len(m['joints'])} joints, action dim {sum(a['dim'] for a in m['actions'])}"}

    def sim_get_state(self, fields=None):
        r = self.s.sim.sim_api().call("get_state", fields=fields)
        return {**r, "summary": f"tick {r['status']['tick']}"}

    def sim_control(self, action):
        api = self.s.sim.sim_api()
        r = {"pause": lambda: api.call("pause"), "resume": lambda: api.call("resume"),
             "stepped": lambda: api.call("set_mode", mode="stepped"),
             "realtime": lambda: api.call("set_mode", mode="realtime"),
             "status": lambda: api.call("get_status")}.get(action)
        if r is None:
            raise ApiError("INVALID_ARGUMENT", "action: pause | resume | stepped | realtime | status")
        st = r()
        return {**st, "summary": f"mode {st['mode']}{' (paused)' if st['paused'] else ''}"}

    def sim_step(self, n=1, targets=None, until_done=False):
        n = int(n)
        r = self.s.sim.sim_api().call("step", timeout=max(30.0, n * 0.2), n=n, targets=targets,
                                      until_done=bool(until_done))
        return {**r, "summary": f"{r['steps']} steps, reward {r['reward_sum']}"}

    def sim_set_joint_targets(self, targets=None, clear=False):
        api = self.s.sim.sim_api()
        r = api.call("clear_joint_targets") if clear or not targets else api.call("set_joint_targets", targets=targets)
        return {**r, "summary": f"{len(r['overridden'])} joint targets"}

    def experiment_get_episode(self):
        r = self.s.sim.sim_api().call("get_episode")
        return {**r, "summary": f"episode {r['id']} seed {r['seed']} steps {r['steps']}"}

    def _api_or_none(self):
        st = self.s.sim.status()
        return self.s.sim.api if st.get("sim_api") else None

    def _sim_json(self) -> dict:
        r = self._ensure_link().call("sim_json")
        out = {}
        for topic, v in (r.get("data") or {}).items():
            try:
                out[topic] = json.loads(v["data"])
            except ValueError:
                continue
        return out

    def scene_get_objects(self):
        api = self._api_or_none()
        if api is not None:
            objs = api.call("get_state", fields=["objects"])["objects"]
            return {"objects": objs, "frame": "env (task origin)", "source": "sim_api", "summary": f"{len(objs)} objects"}
        st = self._sim_json().get("rt/sim_state")
        if not st:
            raise ApiError("INVALID_SIM_STATE", "没有收到仿真的 rt/sim_state（仿真是否在运行？）")
        init = st.get("init_state")
        init = json.loads(init) if isinstance(init, str) else (init or {})
        objs = {}
        for kind in ("rigid_object", "articulation"):
            for name, s in (init.get(kind) or {}).items():
                if name == "robot" or "root_pose" not in s:
                    continue
                pose = s["root_pose"][0]
                o = {"type": kind, "pos": [round(v, 4) for v in pose[:3]], "quat_xyzw": [round(v, 5) for v in pose[3:7]]}
                if s.get("joint_position"):
                    o["joint_pos"] = [round(v, 4) for v in s["joint_position"][0]]
                objs[name] = o
        return {"objects": objs, "frame": "world", "source": "dds rt/sim_state", "task": st.get("task_name"),
                "summary": f"{len(objs)} objects"}

    def task_get_reward(self):
        api = self._api_or_none()
        if api is not None:
            r = api.call("get_state", fields=["rewards", "terminations"])
            return {"rewards": r["rewards"], "terminations": r["terminations"], "success": r.get("success"),
                    "source": "sim_api", "summary": f"reward {r['rewards']['total']}"}
        rw = self._sim_json().get("rt/rewards_state")
        if rw is None:
            raise ApiError("UNSUPPORTED_CAPABILITY", "仿真没有发布 rt/rewards_state；用 --sim_api 启动可读取奖励与终止状态")
        return {"rewards": rw, "source": "dds rt/rewards_state", "summary": "reward (dds)"}

    def job_status(self, id, lines=40):
        job = self.s.jobs.get(id)
        if job is None:
            raise KeyError(f"未知任务 {id}")
        return {**job.info(), "log": job.tail(int(lines)), "summary": "running" if job.running else
                f"done ({job.returncode})"}


def _brief(st: dict) -> dict:
    return {k: st.get(k) for k in ("running", "task", "robot", "end_effector", "phase", "phase_label", "progress",
                                   "errors", "command")}
