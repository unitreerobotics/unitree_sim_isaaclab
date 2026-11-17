# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Client of the simulator's API (sim_api/server.py, sim_main.py --sim_api): ZMQ REQ on localhost, one request at a
time (a lock serialises callers), a fresh socket after a timeout (a REQ socket cannot recover from a lost reply)."""

from __future__ import annotations

import itertools
import json
import threading

from launcher.errors import ApiError

DEFAULT_PORT = 55570


class SimApiClient:
    def __init__(self, port: int = DEFAULT_PORT, host: str = "127.0.0.1"):
        self.addr = f"tcp://{host}:{port}"
        self._lock = threading.Lock()
        self._sock = None
        self._ids = itertools.count(1)

    def _socket(self):
        import zmq

        if self._sock is None:
            self._sock = zmq.Context.instance().socket(zmq.REQ)
            self._sock.setsockopt(zmq.LINGER, 0)
            self._sock.connect(self.addr)
        return self._sock

    def _reset(self):
        if self._sock is not None:
            self._sock.close(0)
            self._sock = None

    def call(self, cmd: str, timeout: float = 30.0, **args) -> dict:
        """data of a successful reply; raises ApiError(code, message) otherwise."""
        import zmq

        rid = f"sim-{next(self._ids)}"
        with self._lock:
            s = self._socket()
            try:
                s.send(json.dumps({"id": rid, "cmd": cmd, "args": {**args, "timeout": timeout}}).encode())
                if not s.poll(int((timeout + 5.0) * 1000)):
                    self._reset()
                    raise ApiError("TIMEOUT", f"仿真 API 无响应（{cmd}）：仿真是否以 --sim_api 启动并在运行？")
                reply = json.loads(s.recv())
            except zmq.ZMQError as e:
                self._reset()
                raise ApiError("BACKEND_ERROR", f"仿真 API 通信失败: {e}")
        if not reply.get("ok"):
            raise ApiError(reply.get("code") or "BACKEND_ERROR", reply.get("error") or "失败")
        data = reply.get("data")
        if isinstance(data, dict):
            data.setdefault("_meta", {"tick": reply.get("tick"), "sim_time": reply.get("sim_time"),
                                      "request_id": reply.get("request_id")})
        return data

    def available(self) -> bool:
        try:
            self.call("ping", timeout=1.0)
            return True
        except ApiError:
            return False

    def close(self):
        with self._lock:
            self._reset()
