# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""HTTP server of the launcher (aiohttp): the web UI and the JSON API (also used by agents / the MCP server)."""

from __future__ import annotations

import asyncio
import functools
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


def err(msg, status=400, code="INVALID_ARGUMENT", request_id=None):
    return web.json_response({"ok": False, "error": str(msg), "code": code, "request_id": request_id},
                             status=status, dumps=functools.partial(__import__("json").dumps, ensure_ascii=False))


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
            return err(msg, status, code, rid)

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
    allowed = {"launch", "real", "agent", "python"}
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
def sim_stop_external(request, body):
    from launcher.sim import stop_external

    return {"stopped": stop_external(body.get("pids") or [])}


SIM_API_UI = {"get_status", "get_state", "pause", "resume", "set_mode", "step", "reset", "clear_joint_targets",
              "get_episode", "manifest"}


@api
def sim_control(request, body):
    """Simulation API of the running simulator, for the UI (sim_api/server.py commands)."""
    cmd = body.get("cmd")
    if cmd not in SIM_API_UI:
        raise ValueError(f"命令不允许: {cmd}")
    args = {k: v for k, v in (body.get("args") or {}).items()}
    return S.sim.sim_api().call(cmd, timeout=float(args.pop("timeout", 60.0)), **args)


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
    iface = body.get("real_iface") or ""
    st = S.link.connect(robot, body.get("end_effector") or "", real_iface=iface, gear=body.get("gear") or "low")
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


@api
def calib_excitation(request, body):
    return calib.excitation(body.get("axis", "linear"), float(body.get("amplitude", 0.2)), int(body.get("repeats", 1)))


@api
def calib_excite(request, body):
    """Excitation sequence to the targets, recorded (recording stops by itself at the end)."""
    targets = body.get("targets") or ["sim"]
    if "real" in targets and not body.get("confirm_real"):
        raise PermissionError("请先勾选安全确认")
    seq = calib.excitation(body.get("axis", "linear"), float(body.get("amplitude", 0.2)), int(body.get("repeats", 1)))
    meta = None
    if body.get("record", True):
        mode = "excite_real" if "real" in targets else "excite_sim"
        meta = S.link.start_recording(body.get("label") or f"excite-{body.get('axis', 'linear')}", mode,
                                      notes=f"axis {body.get('axis')}, amplitude {body.get('amplitude')}, targets {targets}")
    try:
        S.link.call("base_sequence", targets=targets, segments=seq["segments"], confirm_real=bool(body.get("confirm_real")),
                    name="excite")
    except Exception:
        if meta:
            S.link.stop_recording()
        raise
    if meta:
        asyncio.run_coroutine_threadsafe(_stop_recording_after("excite", meta["id"]), LOOP)
    return {"sequence": seq, "recording": meta}


async def _stop_recording_after(activity: str, rid: str):
    await asyncio.sleep(1.0)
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
    rid = body["id"]
    meta = read_meta(rid)
    if meta is None:
        raise KeyError("录制不存在")
    cfg = S.link.config or {}
    if not S.link.connected or cfg.get("robot") != meta["robot"]:
        raise RuntimeError(f"请先连接 {P.get_robot(meta['robot'])['label']}（仿真需在运行中）")
    sim_task = ((S.link.snapshot or {}).get("sides", {}).get("sim") or {}).get("task")
    if not sim_task:
        raise RuntimeError("仿真没有在运行（未收到 rt/sim_state）")
    S.link.call("replay", dir=rec_dir(rid), reset=bool(body.get("reset", True)), speed=float(body.get("speed", 1.0)))
    return {"replaying": rid, "sim_task": sim_task}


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
    return {"python": py, "mcp_server": mcp, "url": BASE_URL,
            "claude_cmd": f"claude mcp add unitree-sim -- {py} {mcp} --url {BASE_URL}",
            "json_config": {"mcpServers": {"unitree-sim": {"command": py, "args": [mcp, "--url", BASE_URL]}}},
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
    for name in ("app.js", "style.css"):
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
    r.add_get("/api/catalog", get_catalog)
    r.add_get("/api/settings", get_settings)
    r.add_post("/api/settings", post_settings)
    r.add_get("/api/state", state)
    r.add_post("/api/sim/preview", sim_preview)
    r.add_post("/api/sim/start", sim_start)
    r.add_post("/api/sim/stop", sim_stop)
    r.add_get("/api/sim/log", sim_log)
    r.add_post("/api/sim/stop_external", sim_stop_external)
    r.add_post("/api/sim/control", sim_control)
    r.add_get("/api/camera", camera_image)
    r.add_get("/api/fs", fs_list)
    r.add_get("/api/net/interfaces", net_interfaces)
    r.add_post("/api/task/analyze", task_analyze)
    r.add_post("/api/task/generate", task_generate)
    r.add_get("/api/task/scenes", task_scenes)
    r.add_post("/api/task/override", task_override)
    r.add_post("/api/task/registry/refresh", task_registry_refresh)
    r.add_get("/api/job/{id}/log", job_log)
    r.add_post("/api/job/{id}/stop", job_stop)
    r.add_post("/api/dds/connect", dds_connect)
    r.add_post("/api/dds/disconnect", dds_disconnect)
    r.add_post("/api/dds/cmd", dds_cmd)
    r.add_post("/api/calib/excitation", calib_excitation)
    r.add_post("/api/calib/excite", calib_excite)
    r.add_post("/api/calib/record/start", calib_record_start)
    r.add_post("/api/calib/record/stop", calib_record_stop)
    r.add_get("/api/calib/recordings", calib_recordings)
    r.add_delete("/api/calib/recordings/{id}", calib_delete)
    r.add_post("/api/calib/replay", calib_replay)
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
