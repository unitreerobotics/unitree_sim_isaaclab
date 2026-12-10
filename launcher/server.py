# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""HTTP server of the launcher (aiohttp): the web UI and the JSON API (also used by agents / the MCP server)."""

from __future__ import annotations

import asyncio
import functools
import json
import os
import secrets
import socket
import time
import uuid

from aiohttp import web

from launcher import calib, camera, catalog, task_builder
from launcher import robot_profiles as P
from launcher.agent_tools import AgentTools
from launcher.config import REAL_DOMAIN, REPO, SIM_DOMAIN, WEB_DIR, load_settings, replace_setting, update_settings
from launcher.dds_link import DdsLink, delete_recording, list_recordings, read_meta, rec_dir
from launcher.errors import classify
from launcher.jobs import JobManager
from launcher.sim import SimService


class Services:
    def __init__(self):
        self.jobs = JobManager()
        self.sim = SimService(self.jobs)
        self.link = DdsLink()
        self.agent = AgentTools(self)
        self.watchers = set()


S: Services = None  # set in make_app


# ------------------------------------------------------------------------------------------------ helpers
def ok(data=None, **kw):
    return web.json_response({"ok": True, **({"data": data} if data is not None else {}), **kw},
                             dumps=functools.partial(__import__("json").dumps, ensure_ascii=False, default=str))


def err(msg, status=400, code="INVALID_ARGUMENT", request_id=None, details=None):
    return web.json_response({"ok": False, "error": str(msg), "code": code, "request_id": request_id,
                              **({"details": details} if details else {})},
                             status=status, dumps=functools.partial(__import__("json").dumps, ensure_ascii=False, default=str))


def api(fn):
    """JSON handler: blocking work in a thread, exceptions -> {ok: false, error}."""

    @functools.wraps(fn)
    async def wrapper(request):
        rid = request.headers.get("X-Request-Id") or uuid.uuid4().hex[:12]
        try:
            body = {}
            if request.method in ("POST", "PUT", "DELETE") and request.can_read_body:
                try:
                    body = await request.json()
                except ValueError:
                    return err("request body is not JSON", 400, "INVALID_ARGUMENT", rid)
            request["rid"] = rid
            res = await asyncio.to_thread(fn, request, body)
            if isinstance(res, web.StreamResponse):
                return res
            return ok(res, request_id=rid)
        except Exception as e:  # error model: launcher/errors.py
            code, msg, status = classify(e)
            if code == "BACKEND_ERROR":
                import traceback

                traceback.print_exc()
            return err(msg, status, code, rid, getattr(e, "details", None))

    return wrapper


# ------------------------------------------------------------------------------------------------ catalog / sim
@api
def get_catalog(request, body):
    st = load_settings()
    summ = catalog.summary()
    return {**summ, "usd_profiles": task_builder.profiles(), "launch": st["launch"], "history": st["history"],
            "profiles": P.public_profiles(summ["robot_types"], list(summ["end_effectors"])),
            "cameras": list(camera.CAMERAS)}


@api
def task_override(request, body):
    """Robot type / end effector of a task chosen in the UI. Choosing the automatic result (or clear) removes the
    override, so only real corrections are stored."""
    tid = body.get("task")
    info = catalog.find(tid) if tid else None
    if info is None:
        raise KeyError(f"未注册的任务: {tid}")
    overrides = dict(load_settings().get("task_overrides") or {})
    robot, ee = body.get("robot"), (body.get("end_effector") or None)
    auto = info.get("auto") or {}
    if body.get("clear") or (robot == auto.get("robot") and ee == auto.get("end_effector")):
        overrides.pop(tid, None)
    else:
        args = catalog.sim_main_args()
        if robot not in args["robot_types"]:
            raise ValueError(f"--robot_type 必须是 sim_main.py 支持的值: {', '.join(args['robot_types'])}")
        choices = catalog.end_effector_choices(catalog.catalog())
        if ee is not None and ee not in choices:
            raise ValueError(f"未知末端执行器 {ee}（可选: {', '.join(choices)}）")
        overrides[tid] = {"robot": robot, "end_effector": ee, "hand_flag": choices[ee]["flag"] if ee else None}
    replace_setting("task_overrides", overrides)
    catalog.invalidate()
    return catalog.find(tid)


@api
def task_registry_refresh(request, body):
    from launcher.task_registry import REGISTRY

    REGISTRY.refresh(wait=bool(body.get("wait")))
    catalog.invalidate()
    return REGISTRY.status()


@api
def get_settings(request, body):
    return load_settings()


@api
def post_settings(request, body):
    allowed = {"launch", "real", "agent"}
    return update_settings({k: v for k, v in body.items() if k in allowed})


@api
def sim_preview(request, body):
    argv, env = catalog.build_command(body["task"], body.get("options") or {}, load_settings()["python"])
    return {"command": catalog.command_string(argv, env)}


@api
def sim_start(request, body):
    return S.sim.start(body["task"], body.get("options") or {})


@api
def sim_stop(request, body):
    return S.sim.stop()


@api
def sim_port_check(request, body):
    """Occupied simulator ports (image server, camera streams, simulation API) and who holds them."""
    return {"port_conflict": S.sim.port_check(body.get("options") or {})}


@api
def sim_port_kill(request, body):
    """Terminate a leftover image server that blocks a simulator port (nothing else is terminated)."""
    from launcher import ports

    r = ports.kill_orphan(int(body["pid"]), S.sim.api_port(body.get("options") or {}))
    return {**r, "port_conflict": S.sim.port_check(body.get("options") or {})}


@api
def sim_stop_external(request, body):
    from launcher.sim import stop_external

    return {"stopped": stop_external(body.get("pids") or [])}


SIM_API_UI = {"get_status", "get_state", "pause", "resume", "set_mode", "step", "reset", "clear_joint_targets",
              "get_episode", "manifest"}
SIM_API_QUICK = {"get_status", "get_state", "get_episode", "manifest"}


@api
def sim_control(request, body):
    """Simulation API of the running simulator, for the UI (sim_api/server.py commands)."""
    cmd = body.get("cmd")
    if cmd not in SIM_API_UI:
        raise ValueError(f"命令不允许: {cmd}")
    args = {k: v for k, v in (body.get("args") or {}).items()}
    # the UI polls get_state every second: a short timeout, so a simulator that is shutting down does not keep the
    # API client (and with it the next start) blocked for a minute
    default = 5.0 if cmd in SIM_API_QUICK else 60.0
    return S.sim.sim_api().call(cmd, timeout=float(args.pop("timeout", default)), **args)


@api
def sim_log(request, body):
    return S.sim.log(int(request.query.get("since", 0)))


@api
def state(request, body):
    """Everything the UI polls (once per second)."""
    q = request.query
    link = S.link
    return {
        "time": time.time(),
        "sim": S.sim.status(),
        "sim_log": S.sim.log(int(q.get("sim_log_since", 0))) if q.get("sim_log_since") is not None else None,
        "dds": {"connected": link.connected, "config": link.config, "fatal": link.fatal,
                "recording": link.current_recording,
                "snapshot": link.snapshot if q.get("dds") == "1" else None,
                "activities": (link.snapshot or {}).get("activities") if link.connected else {},
                "mirror": (link.snapshot or {}).get("mirror") if link.connected else None,
                "events": link.events_since(int(q.get("events_since", 0)))},
        "jobs": S.jobs.list("task")[:10],
        "agent_log": list(S.agent.log)[-30:] if q.get("agent") == "1" else None,
    }


async def camera_image(request):
    target = request.query.get("target", "sim")
    cam = request.query.get("camera", "head")
    host = "127.0.0.1" if target == "sim" else load_settings()["real"].get("image_host")
    if not host:
        return err("未设置真机图像服务 IP")
    try:
        jpg = await asyncio.to_thread(camera.snapshot, host, cam, 1.5)
    except Exception as e:
        return err(e, 404)
    return web.Response(body=jpg, content_type="image/jpeg", headers={"Cache-Control": "no-store"})


# ------------------------------------------------------------------------------------------------ files / network
@api
def fs_list(request, body):
    exts = tuple(e.strip().lower() for e in request.query.get("ext", "").split(",") if e.strip())
    return task_builder.browse(request.query.get("path", ""), exts, request.query.get("dirs") == "1")


@api
def net_interfaces(request, body):
    import psutil

    stats = psutil.net_if_stats()
    out = []
    for name, addrs in psutil.net_if_addrs().items():
        if name == "lo" or name.startswith(("docker", "veth", "br-", "virbr")):
            continue
        ipv4 = [a.address for a in addrs if a.family == socket.AF_INET]
        st = stats.get(name)
        out.append({"name": name, "ipv4": ipv4, "up": bool(st and st.isup),
                    "wired": not name.startswith(("wl", "wlan"))})
    out.sort(key=lambda x: (not x["up"], not x["ipv4"], not x["wired"], x["name"]))
    return out


# ------------------------------------------------------------------------------------------------ task builder
@api
def task_analyze(request, body):
    return task_builder.start(S.jobs, body, "analyze").info()


@api
def task_generate(request, body):
    return task_builder.start(S.jobs, body, "generate").info()


@api
def task_topview(request, body):
    return task_builder.topview(S.jobs, body)


@api
def task_scenes(request, body):
    return task_builder.list_scenes()


@api
def job_log(request, body):
    job = S.jobs.get(request.match_info["id"])
    if job is None:
        raise KeyError("job not found")
    return {**job.info(), **job.log(int(request.query.get("since", 0)))}


@api
def job_stop(request, body):
    job = S.jobs.get(request.match_info["id"])
    if job is None:
        raise KeyError("job not found")
    job.stop(grace=5.0)
    return job.info()


# ------------------------------------------------------------------------------------------------ DDS / calibration
@api
def dds_connect(request, body):
    robot = body.get("robot")
    if robot not in catalog.robot_types():
        raise ValueError("请选择机器人")
    if robot not in P.CALIB_ROBOTS:
        raise ValueError(f"真机校准目前只支持 {', '.join(P.get_robot(r)['label'] for r in P.CALIB_ROBOTS)}")
    iface = body.get("real_iface") or ""
    st = S.link.connect(robot, body.get("end_effector") or "", real_iface=iface, gear=body.get("gear") or P.DEFAULT_GEAR,
                        sim_iface=S.sim.dds_iface())
    update_settings({"real": {"interface": iface, "robot": robot, "end_effector": body.get("end_effector") or "",
                              "image_host": body.get("image_host", load_settings()["real"].get("image_host", ""))}})
    return {k: v for k, v in st.items() if k != "snapshot"}


@api
def dds_disconnect(request, body):
    if S.link.current_recording:
        S.link.stop_recording()
    S.link.disconnect()
    return {"connected": False}


ALLOWED_DDS = {"mirror", "estop", "reset_sim", "stop_activity", "base", "set_joints"}


@api
def dds_cmd(request, body):
    cmd = body.pop("cmd", None)
    if cmd not in ALLOWED_DDS:
        raise ValueError(f"命令不允许: {cmd}")
    if cmd == "base" and body.get("target") == "real" and not body.get("confirm_real"):
        raise PermissionError("向真机发送底盘命令需要确认")
    if cmd == "set_joints" and body.get("target", "sim") != "sim":
        raise PermissionError("关节命令只允许发给仿真")
    S.link.call(cmd, **body)
    return {"cmd": cmd}


ARM_CHECKLIST = {  # every item must be confirmed before each run on the real robot
    "area": "机器人周围安全半径内无人、无障碍物（桌子等已移开）",
    "estop": "遥控器 / 急停在手边，有人专门看护，随时可以按急停",
    "others_off": "已关闭 unirobot、xr_teleoperate、键盘工具等所有会控制手臂的程序",
    "debug_mode": "机器人处于调试模式（手臂不受厂商运控控制，自然下垂），机器人站稳 / 底盘不动",
    "hand": "末端执行器（夹爪 / 灵巧手）与连接时选择的一致，激励中保持固定姿态，手里没有拿任何东西（多出的质量会被当成关节偏差）",
}


def _arm_start(robot: str, side: str):
    """(measured commanded joints, lift height) of a side when its rt/lowstate is fresh, else (None, None): the plan
    then starts from the typical hanging pose at the preview lift height."""
    from launcher import arm_excite as AE

    sd = ((S.link.snapshot or {}).get("sides") or {}).get(side, {}) if S.link.connected else {}
    q = (sd.get("lowstate") or {}).get("q") or []
    slots = AE.motors(robot)["slots"]
    if len(q) <= max(slots):
        return None, None
    return [q[i] for i in slots], (sd.get("base") or {}).get("height")


@api
def calib_sim_start(request, body):
    """Start the empty calibration environment of the robot (tasks/calib_tasks; hidden from the task list), with the
    launch options of the launch page but without cameras, the lift at the real robot's measured height."""
    cfg = S.link.config or {}
    robot = body.get("robot") or cfg.get("robot")
    ee = body.get("end_effector") if "end_effector" in body else cfg.get("end_effector")
    if robot not in P.CALIB_ROBOTS:
        raise ValueError("校准空场景只支持 G1-D / R1-A7-D / H2-D")
    task = catalog.calib_task(robot, ee or None)
    if task is None:
        raise ValueError(f"没有 {robot} 的校准空场景任务（tasks/calib_tasks）")
    st = S.sim.status()
    if st["running"]:
        if st["task"] == task["id"]:
            return {"sim": st, "task": task["id"], "lift": None, "already": True}
        raise RuntimeError(f"仿真正在运行 {st['task']}，请先停止")
    lift = body.get("calib_lift")  # explicit (align_optimize passes the real robot's recorded lift height)
    if lift is None:
        real = ((S.link.snapshot or {}).get("sides") or {}).get("real") or {} if S.link.connected else {}
        if (real.get("base") or {}).get("height") is not None:
            lift = float(real["base"]["height"])
    opts = {k: v for k, v in (load_settings().get("launch") or {}).items()
            if k not in ("file_path", "generate_data_dir", "rerun_log", "modify_light", "modify_camera", "extra_args")}
    opts.update(mode="teleop", cameras=[], calib_lift=lift)
    return {"sim": S.sim.start(task["id"], opts, remember=False), "task": task["id"], "lift": lift}


@api
def calib_arm_plan(request, body):
    """Animation / summary of the arm excitation plan (before connecting: from the typical hanging pose)."""
    from launcher import arm_excite as AE

    robot = body.get("robot") or (S.link.config or {}).get("robot")
    if robot not in AE.ROBOTS:
        raise ValueError("手臂激励只支持 G1-D / R1-A7-D / H2-D")
    ee = AE.end_effector(robot, body.get("end_effector") if "end_effector" in body else (S.link.config or {}).get("end_effector"))
    start, lift, side = None, None, None
    if S.link.connected and (S.link.config or {}).get("robot") == robot:
        side = "real"
        start, lift = _arm_start(robot, side)
    scale, joints = float(body.get("scale") or 0.5), body.get("joints")
    warning = None
    try:
        plan = AE.make_plan(robot, start, scale, joints, lift=lift, ee=ee)
    except AE.CollisionError as e:  # e.g. the R1-A7-D lift too low: show the plan at the recommended lift height
        rec = AE.ROBOTS[robot]["lift"]["preview"]
        warning = (f"按{'真机' if side == 'real' else '仿真'}当前姿态（升降 {lift if lift is not None else '?'} m）无法安全执行：{e}。"
                   f"下面是从典型姿态（手臂自然下垂、腰部回正、升降 {rec} m）开始时的动作，请先调整机器人姿态")
        start, lift = None, None
        plan = AE.make_plan(robot, None, scale, joints, ee=ee)
    out = AE.preview(robot, plan, fps=float(body.get("fps") or 20.0))
    out["start_source"] = "measured" if start is not None else "typical"
    out["warning"] = warning
    out["checklist"] = ARM_CHECKLIST
    return out


@api
def calib_arm_model(request, body):
    """3D model of a robot for the browser (URDF joints + simplified visual meshes, launcher/urdf_model.py)."""
    from launcher import arm_excite as AE
    from launcher import urdf_model

    robot = body.get("robot")
    if robot not in AE.ROBOTS:
        raise ValueError("只支持 G1-D / R1-A7-D / H2-D")
    return urdf_model.cached(AE.urdf_path(robot, body.get("end_effector")))


@api
def calib_arm_excite(request, body):
    """Arm excitation of the real robot (recorded; the recording stops by itself)."""
    from launcher import arm_excite as AE

    robot = (S.link.config or {}).get("robot")
    if not S.link.connected or robot not in AE.ROBOTS:
        raise ValueError("先连接 G1-D / R1-A7-D / H2-D")
    # the real robot only: its parameters are identified against the URDF model; the simulator is checked afterwards
    # with "replay into the simulator" of the recording (the same commands)
    if not (S.link.config or {}).get("real_iface"):
        raise ValueError("未连接真机：请选择连接真机的网卡后重新连接")
    targets = ["real"]
    dry = bool(body.get("dry_run"))
    if not body.get("confirm_real"):
        raise PermissionError("向真机发送手臂命令需要确认")
    if not dry:
        missing = [v for k, v in ARM_CHECKLIST.items() if not (body.get("checklist") or {}).get(k)]
        if missing:
            raise PermissionError("请逐项确认安全检查：" + "；".join(missing))
    meta = None
    if body.get("record", True):
        mode = "arm_excite_real" + ("_dry" if dry else "")
        meta = S.link.start_recording(body.get("label") or "arm-excite", mode,
                                      notes=f"arm excitation, scale {body.get('scale')}, joints {body.get('joints')}, targets {targets}")
    try:  # the worker answers after its quick checks (planning runs inside the activity)
        S.link.call("arm_excite", timeout=20.0, targets=targets, confirm_real=bool(body.get("confirm_real")), dry_run=dry,
                    scale=float(body.get("scale") or 0.5), joints=body.get("joints"))
    except Exception:
        # never leave a run behind that the page believes failed (e.g. a reply timeout): stop it, then the recording
        try:
            S.link.call("stop_activity", name="arm_excite")
        except Exception:
            pass
        if meta:
            S.link.stop_recording()
        raise
    if meta:
        asyncio.run_coroutine_threadsafe(_stop_recording_after("arm_excite", meta["id"]), LOOP)
    return {"recording": meta}


@api
def calib_motion_release(request, body):
    """Put the connected real robot into debug mode (release its vendor motion service, e.g. R1-A7-D "ai")."""
    from launcher import arm_excite as AE
    from launcher import motion_service

    cfg = S.link.config or {}
    robot = cfg.get("robot")
    if robot not in AE.ROBOTS or not cfg.get("real_iface"):
        raise ValueError("先连接真机（G1-D / R1-A7-D / H2-D）")
    service = AE.ROBOTS[robot]["motion_service"]
    if not service:
        return {"before": "", "released": False, "note": f"{AE.ROBOTS[robot]['label']} 不需要释放运控服务"}
    if not body.get("confirm"):
        raise PermissionError("进入调试模式前需要确认（手臂可能卸力下垂）")
    return motion_service.release(service, cfg["real_iface"])


async def _stop_recording_after(activity: str, rid: str):
    """Stop the recording ``rid`` once ``activity`` has run and ended (it may take a while to show up in the
    snapshots: up to 15 s)."""
    t0 = time.time()
    while S.link.connected and time.time() - t0 < 15.0 and activity not in ((S.link.snapshot or {}).get("activities") or {}):
        await asyncio.sleep(0.2)
    while S.link.connected and activity in ((S.link.snapshot or {}).get("activities") or {}):
        await asyncio.sleep(0.3)
    await asyncio.sleep(1.5)  # response settles
    rec = S.link.current_recording
    if rec and rec["id"] == rid:
        await asyncio.to_thread(S.link.stop_recording)


@api
def calib_record_start(request, body):
    mode = body.get("mode", "real")
    if mode == "mirror":
        S.link.call("mirror", on=True)
    return S.link.start_recording(body.get("label", ""), mode, body.get("notes", ""), float(body.get("max_hz") or 0))


@api
def calib_record_stop(request, body):
    meta = S.link.stop_recording()
    if (S.link.snapshot or {}).get("mirror", {}).get("on"):
        S.link.call("mirror", on=False)
    return meta


@api
def calib_recordings(request, body):
    return list_recordings()


@api
def calib_delete(request, body):
    delete_recording(request.match_info["id"])
    return {"deleted": request.match_info["id"]}


@api
def calib_replay(request, body):
    """Replay the recorded real commands into the simulator (and record its response). Without a running simulator
    the empty calibration environment of the robot is started first (tasks/calib_tasks), the replay follows once it
    publishes its state."""
    rid = body["id"]
    meta = read_meta(rid)
    if meta is None:
        raise KeyError("录制不存在")
    cfg = S.link.config or {}
    if not S.link.connected or cfg.get("robot") != meta["robot"]:
        raise RuntimeError(f"请先连接 {P.get_robot(meta['robot'])['label']}")
    reset, speed = bool(body.get("reset", True)), float(body.get("speed", 1.0))
    sim_task = ((S.link.snapshot or {}).get("sides", {}).get("sim") or {}).get("task")
    if sim_task:
        S.link.call("replay", dir=rec_dir(rid), reset=reset, speed=speed)
        return {"replaying": rid, "sim_task": sim_task}
    st = S.sim.status()
    if st["running"] and not str(st["task"] or "").startswith("Isaac-Calib-"):
        raise RuntimeError(f"仿真 {st['task']} 正在启动或没有响应，请稍候，或先在启动页停止它")
    if not st["running"]:
        r = calib_sim_start.__wrapped__(request, {"robot": meta["robot"],
                                                  "end_effector": meta.get("end_effector") or cfg.get("end_effector")})
        st = r["sim"]
    asyncio.run_coroutine_threadsafe(_replay_when_ready(rid, reset, speed), LOOP)
    return {"replaying": rid, "starting": st.get("task")}


async def _replay_when_ready(rid: str, reset: bool, speed: float):
    """Start the replay once the simulator publishes its state (it takes ~1-3 min to start)."""
    t0 = time.time()
    while time.time() - t0 < 600:
        await asyncio.sleep(2.0)
        if not S.link.connected or not S.sim.status()["running"]:
            return
        sim = ((S.link.snapshot or {}).get("sides") or {}).get("sim") or {}
        if sim.get("task") and sim.get("lowstate"):
            await asyncio.sleep(3.0)  # let it settle
            try:
                await asyncio.to_thread(S.link.call, "replay", dir=rec_dir(rid), reset=reset, speed=speed)
            except Exception as e:  # noqa: BLE001
                print(f"[calib] replay of {rid} failed: {e}", flush=True)
            return


@api
def calib_replay_both(request, body):
    """两次回放到仿真：baseline（UNITREE_SIM_ALIGN=0，理想响应）和 aligned（当前 robots/sysid 参数），各存到
    sim_runs/baseline、sim_runs/aligned（阶段 0 的对齐前后数字）。不需要真机，但要仿真能启动。"""
    rid = body["id"]
    meta = read_meta(rid)
    if meta is None:
        raise KeyError("录制不存在")
    cfg = S.link.config or {}
    if not S.link.connected or cfg.get("robot") != meta["robot"]:
        raise RuntimeError(f"请先连接 {P.get_robot(meta['robot'])['label']}")
    speed = float(body.get("speed", 1.0))
    fut = asyncio.run_coroutine_threadsafe(_replay_both(rid, speed), LOOP)

    def _report(f):  # nobody awaits the future: a failure would otherwise vanish silently
        e = f.exception()
        print(f"[calib] replay_both {rid}: " + (f"失败 {e}" if e else f"完成 {f.result()}"), flush=True)

    fut.add_done_callback(_report)
    return {"replaying_both": rid, "tags": ["baseline", "aligned"]}


async def _wait_until(pred, timeout: float, what: str):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return
        await asyncio.sleep(1.0)
    raise RuntimeError(f"超时：{what}")


def _sim_ready() -> bool:
    sim = ((S.link.snapshot or {}).get("sides") or {}).get("sim") or {}
    return bool(sim.get("task") and sim.get("lowstate"))


def _replay_done(since: int) -> dict | None:
    return next((e for e in S.link.events_since(since) if e.get("event") == "replay_done"), None)


async def _replay_both(rid: str, speed: float):
    """baseline then aligned, each into ``sim_runs/<tag>/``; the simulator is restarted between them (sim_align)."""
    meta = read_meta(rid)
    robot, ee = meta["robot"], meta.get("end_effector")
    task = catalog.calib_task(robot, ee)
    if task is None:
        raise RuntimeError(f"没有 {robot} 的校准空场景任务（tasks/calib_tasks）")
    lift = None  # the real robot's measured lift height at excitation time (arm_excite.json), else default
    try:
        with open(os.path.join(rec_dir(rid), "arm_excite.json")) as f:
            lift = (json.load(f).get("lift") or {}).get("real")
    except (OSError, ValueError):
        pass
    results = {}
    try:
        for tag, sim_align in (("baseline", "off"), ("aligned", "on")):
            if S.sim.status()["running"]:
                S.sim.stop()
                await _wait_until(lambda: not S.sim.status()["running"], 180, f"{tag}：停止旧仿真")
            opts = {k: v for k, v in (load_settings().get("launch") or {}).items()
                    if k not in ("file_path", "generate_data_dir", "rerun_log", "modify_light", "modify_camera", "extra_args")}
            opts.update(mode="teleop", cameras=[], sim_align=sim_align, calib_lift=lift)
            S.sim.start(task["id"], opts, remember=False)
            await _wait_until(_sim_ready, 600, f"{tag}：等待仿真就绪")
            since = S.link.last_seq()
            S.link.call("replay", dir=rec_dir(rid), tag=tag, reset=True, speed=speed)
            await _wait_until(lambda: _replay_done(since) is not None, 900, f"{tag}：回放")
            done = _replay_done(since)
            if done.get("error") or done.get("stopped"):
                raise RuntimeError(f"{tag}：回放未完成（{done.get('error') or '被停止'}）")
            results[tag] = "ok"
    finally:
        if S.sim.status()["running"]:
            S.sim.stop()
    return results


@api
def calib_analyze(request, body):
    return calib.analyze(body["id"])


@api
def calib_analysis(request, body):
    r = calib.load_analysis(request.match_info["id"])
    if r is None:
        raise KeyError("尚未分析")
    return r


@api
def calib_apply(request, body):
    return calib.apply(body["id"], body.get("axes") or [], dry_run=bool(body.get("dry_run")))


@api
def calib_sysid(request, body):
    robot = request.query.get("robot")
    s = calib.current_sysid(robot)
    if s is None:
        return None
    import dataclasses

    return {"file": f"robots/sysid/{P.get_robot(robot)['base']['sysid_module']}.py", **dataclasses.asdict(s)}


# ------------------------------------------------------------------------------------------------ agent
@api
def agent_tools(request, body):
    return S.agent.list()


@api
def agent_call(request, body):
    name = body.get("name")
    return S.agent.call(name, body.get("arguments") or {}, source=body.get("source", "http"), request_id=request["rid"])


@api
def agent_info(request, body):
    py = load_settings()["python"]
    mcp = os.path.join(REPO, "launcher", "mcp_server.py")
    # TOML basic strings take JSON escapes, so json.dumps quotes the paths safely
    toml = f"[mcp_servers.unitree-sim]\ncommand = {json.dumps(py)}\nargs = [{json.dumps(mcp)}]"
    return {"python": py, "mcp_server": mcp, "url": BASE_URL,
            "claude_cmd": f"claude mcp add unitree-sim -- {py} {mcp}",
            "codex_cmd": f"codex mcp add unitree-sim -- {py} {mcp}",
            "codex_toml": toml,
            "json_config": {"mcpServers": {"unitree-sim": {"command": py, "args": [mcp]}}},
            "domains": {"sim": SIM_DOMAIN, "real": REAL_DOMAIN}}


# ------------------------------------------------------------------------------------------------ app
TOKEN = None
BASE_URL = "http://127.0.0.1:8090"
LOOP = None


@web.middleware
async def auth(request, handler):
    if TOKEN and request.path.startswith("/api/"):
        given = request.headers.get("X-Token") or request.query.get("token") or request.cookies.get("launcher_token")
        if not secrets.compare_digest(str(given or ""), TOKEN):
            return err("unauthorized: open the URL with ?token=... printed by launcher.py", 401)
    resp = await handler(request)
    if TOKEN and request.query.get("token") == TOKEN:
        resp.set_cookie("launcher_token", TOKEN, httponly=True, samesite="Strict")
    return resp


async def index(request):
    """index.html with versioned asset URLs (a browser never keeps an outdated app.js / style.css)."""
    html = open(os.path.join(WEB_DIR, "index.html"), encoding="utf-8").read()
    for name in ("app.js", "i18n.js", "style.css", "arm3d.js"):
        v = int(os.path.getmtime(os.path.join(WEB_DIR, name)))
        html = html.replace(f"/static/{name}", f"/static/{name}?v={v}")
    return web.Response(text=html, content_type="text/html", headers={"Cache-Control": "no-store"})


def make_app(token: str | None = None, base_url: str = BASE_URL) -> web.Application:
    global S, TOKEN, BASE_URL
    S, TOKEN, BASE_URL = Services(), token, base_url
    app = web.Application(middlewares=[auth], client_max_size=4 * 1024 * 1024)
    r = app.router
    r.add_get("/", index)
    r.add_static("/static/", WEB_DIR, append_version=False)
    r.add_static("/img/", os.path.join(REPO, "img"))
    os.makedirs(task_builder.TOPVIEW_DIR, exist_ok=True)
    r.add_static("/topview/", task_builder.TOPVIEW_DIR)
    r.add_get("/api/catalog", get_catalog)
    r.add_get("/api/settings", get_settings)
    r.add_post("/api/settings", post_settings)
    r.add_get("/api/state", state)
    r.add_post("/api/sim/preview", sim_preview)
    r.add_post("/api/sim/start", sim_start)
    r.add_post("/api/sim/stop", sim_stop)
    r.add_get("/api/sim/log", sim_log)
    r.add_post("/api/sim/stop_external", sim_stop_external)
    r.add_post("/api/sim/port_check", sim_port_check)
    r.add_post("/api/sim/port_kill", sim_port_kill)
    r.add_post("/api/sim/control", sim_control)
    r.add_get("/api/camera", camera_image)
    r.add_get("/api/fs", fs_list)
    r.add_get("/api/net/interfaces", net_interfaces)
    r.add_post("/api/task/analyze", task_analyze)
    r.add_post("/api/task/generate", task_generate)
    r.add_get("/api/task/scenes", task_scenes)
    r.add_post("/api/task/topview", task_topview)
    r.add_post("/api/task/override", task_override)
    r.add_post("/api/task/registry/refresh", task_registry_refresh)
    r.add_get("/api/job/{id}/log", job_log)
    r.add_post("/api/job/{id}/stop", job_stop)
    r.add_post("/api/dds/connect", dds_connect)
    r.add_post("/api/dds/disconnect", dds_disconnect)
    r.add_post("/api/dds/cmd", dds_cmd)
    r.add_post("/api/calib/sim_start", calib_sim_start)
    r.add_post("/api/calib/arm_plan", calib_arm_plan)
    r.add_post("/api/calib/arm_excite", calib_arm_excite)
    r.add_post("/api/calib/arm_model", calib_arm_model)
    r.add_post("/api/calib/motion_release", calib_motion_release)
    r.add_post("/api/calib/record/start", calib_record_start)
    r.add_post("/api/calib/record/stop", calib_record_stop)
    r.add_get("/api/calib/recordings", calib_recordings)
    r.add_delete("/api/calib/recordings/{id}", calib_delete)
    r.add_post("/api/calib/replay", calib_replay)
    r.add_post("/api/calib/replay_both", calib_replay_both)
    r.add_post("/api/calib/analyze", calib_analyze)
    r.add_get("/api/calib/analysis/{id}", calib_analysis)
    r.add_post("/api/calib/apply", calib_apply)
    r.add_get("/api/calib/sysid", calib_sysid)
    r.add_get("/api/agent/tools", agent_tools)
    r.add_post("/api/agent/call", agent_call)
    r.add_get("/api/agent/info", agent_info)

    async def on_startup(app):
        global LOOP
        LOOP = asyncio.get_running_loop()
        from launcher.task_registry import REGISTRY

        REGISTRY.current()  # starts a background refresh if tasks/ or robots/ changed since the cached registry

    async def on_cleanup(app):
        try:
            S.link.disconnect()
        except Exception:
            pass
        S.jobs.stop_all()
        t0 = time.time()
        while any(j["running"] for j in S.jobs.list()) and time.time() - t0 < 25:
            await asyncio.sleep(0.2)

    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    return app
