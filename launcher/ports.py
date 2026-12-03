# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Who holds the simulator's ports (image server, camera streams, simulation API) - checked before a launch and
when a simulator fails with "Address already in use", shown to the user in a dialog.

Kinds of holders (``kind``):
  orphan_image_server  tools.image_server_process of a simulator that is gone (killed / crashed: its parent is no
                       longer a sim_main.py) - the only kind the launcher offers to terminate
  own_sim              the simulator this launcher runs (or its image server)
  external_sim         a sim_main.py started elsewhere (terminal, another launcher)
  ephemeral            not a server: a connection of another program that got the port as its local (ephemeral)
                       port, e.g. a browser <-> local proxy (32768..60999 is the kernel's ephemeral range; reserving
                       the port with net.ipv4.ip_local_reserved_ports prevents it)
  other                any other program listening on the port
"""
from __future__ import annotations

import time

IMAGE_PORT = 60000  # teleimager config responder (fixed in teleimager)
CAMERA_PORTS = (55555, 55556, 55557)  # head, left wrist, right wrist JPEG streams


def sim_ports(sim_api_port: int | None = None) -> list:
    """(port, purpose) the simulator binds."""
    out = [(IMAGE_PORT, "图像服务（teleimager 配置端口）")] + [(p, f"相机图像流 {n}") for p, n in
                                                         zip(CAMERA_PORTS, ("头部", "左腕", "右腕"))]
    if sim_api_port:
        out.append((int(sim_api_port), "仿真控制接口（--sim_api）"))
    return out


def _proc_info(pid: int | None, own_pids: set) -> dict:
    import psutil

    if not pid:
        return {"pid": None, "name": "?", "cmd": "（无权限查看进程：可能是其它用户 / root 的程序，用 sudo ss -tanp 查看）"}
    try:
        p = psutil.Process(pid)
        cmd = p.cmdline()
        info = {"pid": pid, "name": p.name(), "cmd": " ".join(cmd)[:300], "user": p.username(),
                "started": time.strftime("%m-%d %H:%M:%S", time.localtime(p.create_time())), "ppid": p.ppid()}
        parents = [a for a in p.parents()]
        info["_own"] = bool(own_pids & ({pid} | {a.pid for a in parents}))
        info["_sim_parent"] = any(any(c.endswith("sim_main.py") for c in (a.cmdline() or [])) for a in parents
                                  if _safe(a))
        info["_image_server"] = any("tools.image_server_process" in c for c in cmd)
        info["_sim_main"] = any(c.endswith("sim_main.py") for c in cmd)
        return info
    except (psutil.NoSuchProcess, psutil.AccessDenied):
        return {"pid": pid, "name": "?", "cmd": "（进程已退出或无权限）"}


def _safe(p) -> bool:
    try:
        p.cmdline()
        return True
    except Exception:  # noqa: BLE001
        return False


def holders(port: int, own_pids: set | None = None) -> list:
    """Processes / connections that occupy ``port`` locally (LISTEN or a connection whose local port it is)."""
    import psutil

    own_pids = own_pids or set()
    out, seen = [], set()
    for c in psutil.net_connections(kind="inet"):
        if not c.laddr or c.laddr.port != port:
            continue
        if c.status in (psutil.CONN_TIME_WAIT, psutil.CONN_CLOSE, psutil.CONN_FIN_WAIT2) and not c.pid:
            continue  # a closed connection lingering in the kernel (e.g. of the simulator just stopped): no owner, binds fine
        key = (c.pid, c.status)
        if key in seen:
            continue
        seen.add(key)
        h = _proc_info(c.pid, own_pids)
        h["status"] = c.status
        h["local"] = f"{c.laddr.ip}:{c.laddr.port}"
        h["remote"] = f"{c.raddr.ip}:{c.raddr.port}" if c.raddr else ""
        if c.status != psutil.CONN_LISTEN:
            kind = "ephemeral" if not h.get("_image_server") and not h.get("_sim_main") else "own_sim" if h.get("_own") else "other"
        elif h.get("_own"):
            kind = "own_sim"
        elif h.get("_image_server") and not h.get("_sim_parent"):
            kind = "orphan_image_server"
        elif h.get("_sim_main") or h.get("_sim_parent"):
            kind = "external_sim"
        else:
            kind = "other"
        h["kind"] = kind
        h["advice"] = ADVICE[kind]
        h["can_kill"] = kind == "orphan_image_server"
        out.append({k: v for k, v in h.items() if not k.startswith("_")})
    return out


ADVICE = {
    "orphan_image_server": "这是之前一次仿真（已被结束或崩溃）遗留的图像服务进程，可以安全结束。",
    "own_sim": "本工具正在运行的仿真占用了它：先停止当前仿真。",
    "external_sim": "另一个仿真（终端或其它启动器启动）正在使用它：先关闭那个仿真。",
    "ephemeral": "这不是服务端，而是其它程序（例如浏览器与本地代理之间）的一条连接恰好用它作本地临时端口。"
                 "关闭那条连接（重启该程序）即可；长期解决：sudo sysctl -w net.ipv4.ip_local_reserved_ports=60000"
                 "（写入 /etc/sysctl.d/ 永久生效）。",
    "other": "其它程序正在监听这个端口：关闭它，或确认它是否应当占用该端口。",
}


def check(sim_api_port: int | None = None, own_pids: set | None = None) -> list:
    """Occupied simulator ports: [{port, purpose, holders}] (empty: all free)."""
    out = []
    for port, purpose in sim_ports(sim_api_port):
        h = holders(port, own_pids)
        if h:
            out.append({"port": port, "purpose": purpose, "holders": h})
    return out


def kill_orphan(pid: int, sim_api_port: int | None = None) -> dict:
    """Terminate a holder - only an orphan image server that currently holds one of the simulator's ports."""
    import psutil

    pid = int(pid)
    allowed = {h["pid"] for c in check(sim_api_port) for h in c["holders"] if h["can_kill"]}
    if pid not in allowed:
        raise PermissionError(f"PID {pid} 不是占用仿真端口的遗留图像服务进程，不会结束它")
    p = psutil.Process(pid)
    p.terminate()
    try:
        p.wait(timeout=3.0)
    except psutil.TimeoutExpired:
        p.kill()
        p.wait(timeout=2.0)
    return {"killed": pid}


def parse_in_use(line: str) -> int | None:
    """Port of an "Address already in use (addr='tcp://0.0.0.0:60000')" log line, else None."""
    import re

    if "Address already in use" not in line:
        return None
    m = re.search(r":(\d{2,5})'?\)", line) or re.search(r"port[ =:]+(\d{2,5})", line)
    return int(m.group(1)) if m else IMAGE_PORT


def own_pids_of(job) -> set:
    """PIDs of a launcher job and its descendants."""
    import psutil

    if job is None or not job.running:
        return set()
    try:
        p = psutil.Process(job.pid)
        return {p.pid} | {c.pid for c in p.children(recursive=True)}
    except psutil.NoSuchProcess:
        return set()

