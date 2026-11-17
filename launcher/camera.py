# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Camera snapshots from an image server (teleimager ZMQ JPEG streams; the simulator and the real robot serve the
same ports: head 55555, left wrist 55556, right wrist 55557)."""

from __future__ import annotations

import threading

CAMERAS = {"head": 55555, "left_wrist": 55556, "right_wrist": 55557}
_lock = threading.Lock()


def snapshot(host: str = "127.0.0.1", camera: str = "head", timeout: float = 2.0) -> bytes:
    """One JPEG frame; raises TimeoutError when the server sends nothing."""
    import zmq

    port = CAMERAS.get(camera)
    if port is None:
        raise ValueError(f"camera: {', '.join(CAMERAS)}")
    with _lock:
        ctx = zmq.Context.instance()
        s = ctx.socket(zmq.SUB)
        try:
            s.setsockopt(zmq.CONFLATE, 1)
            s.setsockopt(zmq.LINGER, 0)
            s.setsockopt(zmq.RCVTIMEO, int(timeout * 1000))
            s.connect(f"tcp://{host}:{port}")
            s.setsockopt_string(zmq.SUBSCRIBE, "")
            try:
                data = s.recv()
            except zmq.Again:
                raise TimeoutError(f"{host}:{port} 没有图像（仿真 / 图像服务是否在运行？该相机是否启用？）")
        finally:
            s.close()
    if not data.startswith(b"\xff\xd8"):
        raise ValueError("收到的不是 JPEG 图像")
    return data
