#!/usr/bin/env python3
# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Who holds a TCP port, and what to do when the launcher's port is taken (used by launcher.py at start-up).

Linux: the listening socket is found in /proc/net/tcp(6) and matched to its process through /proc/<pid>/fd.
A process owned by another user cannot be inspected: it is reported as such, not guessed.
"""

from __future__ import annotations

import json
import os
import sys
import urllib.request

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LISTEN = "0A"  # TCP state LISTEN in /proc/net/tcp


def _listening_inodes(port: int) -> dict:
    """socket inode -> uid of the socket's owner, for the sockets listening on `port`."""
    inodes = {}
    for name in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            with open(name) as f:
                next(f, None)
                for line in f:
                    parts = line.split()
                    if len(parts) < 10 or parts[3] != LISTEN:
                        continue
                    if int(parts[1].rsplit(":", 1)[1], 16) == port:
                        inodes[parts[9]] = int(parts[7])
        except OSError:
            continue
    return inodes


def owners(port: int) -> list:
    """[{pid, cmd, user}] of the processes listening on `port`. pid is None when the process cannot be read
    (another user's or root's): then only the user of the socket is known. [] when nothing listens (or not Linux)."""
    inodes = _listening_inodes(port)
    if not inodes:
        return []
    found, seen = [], set()
    for pid in filter(str.isdigit, os.listdir("/proc")):
        fd_dir = f"/proc/{pid}/fd"
        try:
            fds = os.listdir(fd_dir)
        except OSError:  # another user's process: its file descriptors are not readable
            continue
        for fd in fds:
            try:
                link = os.readlink(os.path.join(fd_dir, fd))
            except OSError:
                continue
            if link.startswith("socket:[") and link[8:-1] in inodes:
                found.append({"pid": int(pid), "cmd": _cmdline(pid), "user": _user(pid)})
                seen.add(link[8:-1])
                break
    for inode, uid in inodes.items():  # sockets whose process we could not inspect
        if inode not in seen:
            found.append({"pid": None, "cmd": "?", "user": _uid_name(uid)})
    return found


def _cmdline(pid: str) -> str:
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            return " ".join(a.decode(errors="replace") for a in f.read().split(b"\0") if a)[:200]
    except OSError:
        return "?"


def _uid_name(uid: int) -> str:
    try:
        import pwd
        return pwd.getpwuid(uid).pw_name
    except (KeyError, ImportError):
        return str(uid)


def _user(pid: str) -> str:
    try:
        return _uid_name(os.stat(f"/proc/{pid}").st_uid)
    except OSError:
        return "?"


def launcher_at(port: int, host: str = "127.0.0.1"):
    """The URL of a running launcher on this port (its agent info answers), else None."""
    try:
        with urllib.request.urlopen(f"http://{host}:{port}/api/agent/info", timeout=2) as r:
            body = json.loads(r.read().decode())
        return f"http://{host}:{port}" if body.get("ok") and "domains" in (body.get("data") or {}) else None
    except Exception:
        return None


def free_port_after(port: int, host: str = "127.0.0.1") -> int:
    """The first port above `port` that can be bound now."""
    import socket
    p = port + 1
    while p < 65535:
        with socket.socket() as s:
            try:
                s.bind((host, p))
                return p
            except OSError:
                p += 1
    return port


def busy_message(port: int, host: str = "127.0.0.1", script: str = "launcher.py") -> str:
    """What the user needs to read when the port is taken: who has it, and how to start on another one."""
    py = sys.executable
    launcher = os.path.join(REPO, script)
    other = free_port_after(port, host)
    lines = [f"端口 {port} 已被占用，launcher 没有启动。"]
    running = launcher_at(port, host)
    procs = owners(port)
    for p in procs:
        if p["pid"] is not None:
            lines.append(f"占用者：PID {p['pid']}（用户 {p['user']}）：{p['cmd']}")
        else:
            lines.append(f"占用者：PID 无法读取（进程属于用户 {p['user']}，当前用户无权查看）。")
            lines.append(f"  查 PID：sudo ss -ltnp | grep :{port}")
    if running:
        lines.append(f"这是另一个 launcher，已在 {running} 运行。直接打开它，或结束它后再启动。")
    elif not procs:
        lines.append("占用者：查不到（不在 Linux 上，或连接已结束）。请用 `ss -ltnp | grep :%d` 查看。" % port)
    if procs:
        pids = [str(p["pid"]) for p in procs if p["pid"] is not None]
        lines.append("要结束它：`kill %s`（无法杀时用 `sudo kill ...`），或换一个端口。" % " ".join(pids) if pids
                     else "要结束它：先用上面的 sudo 命令查到 PID，再 `sudo kill <PID>`，或换一个端口。")
    lines.append("换端口启动（例如 %d）：" % other)
    lines.append(f"  {py} {launcher} --port {other} --no-browser")
    lines.append("注意：MCP 服务默认连 8090。launcher 不在 8090 时，MCP 的 --url 必须写成同一个端口：")
    lines.append(f"  --url http://127.0.0.1:{other}")
    return "\n".join(lines)
