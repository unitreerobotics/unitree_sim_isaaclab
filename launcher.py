#!/usr/bin/env python3
# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Unitree Sim Launcher - start simulations, create tasks, calibrate against the real robot, connect agents.

    conda activate unitree_sim_env            # the Isaac Lab environment (the launcher starts sim_main.py with it)
    python launcher.py                         # opens http://127.0.0.1:8090 in the browser
    python launcher.py --port 8091 --no-browser
    python launcher.py --host 0.0.0.0          # reachable from other machines (prints a URL with an access token)

See launcher/README.md.
"""

import argparse
import os
import secrets
import socket
import sys
import threading
import webbrowser

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def _port_free(host: str, port: int) -> bool:
    with socket.socket() as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind((host, port))
            return True
        except OSError:
            return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1", help="bind address (default: this machine only)")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--no-browser", action="store_true", help="do not open the browser")
    ap.add_argument("--token", default=None, help="access token (default: random when --host is not local)")
    a = ap.parse_args()

    try:
        from aiohttp import web
    except ImportError:
        sys.exit("aiohttp is missing: pip install aiohttp (it is in requirements.txt)")
    from launcher import server
    from launcher.config import load_settings, update_settings

    st = load_settings()
    if not os.path.isfile(st["python"]):  # remembered interpreter gone: use the current one
        update_settings({"python": sys.executable})

    local = a.host in ("127.0.0.1", "localhost", "::1")
    token = a.token or (None if local else secrets.token_urlsafe(16))
    if not _port_free(a.host, a.port):
        sys.exit(f"port {a.port} is in use (launcher already running? open http://127.0.0.1:{a.port}) "
                 f"- or choose another one with --port")
    shown = "127.0.0.1" if a.host in ("0.0.0.0", "::") else a.host
    base = f"http://{shown}:{a.port}"
    url = base + (f"/?token={token}" if token else "/")
    app = server.make_app(token=token, base_url=f"http://127.0.0.1:{a.port}")
    print("=" * 64)
    print(" Unitree Sim Launcher")
    print(f"   UI:      {url}")
    print(f"   python:  {load_settings()['python']}")
    print("   DDS:     simulation domain 1, real robot domain 0")
    print("   stop:    Ctrl+C (also stops a simulation started here)")
    print("=" * 64, flush=True)
    if not a.no_browser and os.environ.get("DISPLAY"):
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    web.run_app(app, host=a.host, port=a.port, print=None, handle_signals=True, shutdown_timeout=30)


if __name__ == "__main__":
    main()
