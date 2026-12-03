# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Release the vendor motion service of a real robot (enter debug mode) before low-level arm commands.

Like uni_calib's hand-eye calibration (web/robot_link.py release_motion_service) and unirobot's
MotionServiceSwitcher.release_control_service: MotionSwitcherClient.CheckMode(); when the active service is the
expected one (R1-A7-D: "ai") ReleaseMode() until CheckMode() reports no service (10 s); already released: nothing
to do; any other service: refused (the robot must be put into debug mode by hand). There is no automatic restore:
select the service again or restart the robot. Runs in its own process (unitree_sdk2py channel factory, domain 0
on the robot's network interface).
"""

from __future__ import annotations

import json
import subprocess

from launcher.config import load_settings

_SRC = r"""
import json, sys, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
iface, expected = sys.argv[1], sys.argv[2]
ChannelFactoryInitialize(0, iface) if iface else ChannelFactoryInitialize(0)
def done(**kw):
    print("MOTION_RESULT " + json.dumps(kw, ensure_ascii=False), flush=True); sys.exit(0)
client = MotionSwitcherClient(); client.SetTimeout(2.0); client.Init()
def service():
    code = None
    for _ in range(3):
        code, payload = client.CheckMode()
        if code == 0:
            name = payload.get("name") if isinstance(payload, dict) else None
            if not isinstance(name, str):
                done(error="查询机器人运控状态的返回内容无法识别: %r" % (payload,))
            return name
        if code != 3104:  # 3104: timeout, retry
            break
        time.sleep(1.0)
    done(error="查询机器人运控状态失败（代码 %s）" % code)
before = service()
if not before:
    done(before="", released=False)
if before != expected:
    done(error="机器人当前的运控状态（%s）不是预期的 %s，为安全起见不自动进入调试模式；请先手动让机器人进入调试模式" % (before, expected))
deadline = time.time() + 10.0
name = before
while name:
    code, _ = client.ReleaseMode()
    if code not in (0, 7002):  # 7002: busy, retry
        done(error="进入调试模式失败（代码 %s）" % code)
    if time.time() >= deadline:
        done(error="10 秒内没有确认机器人已进入调试模式")
    time.sleep(1.0 if code == 7002 else 0.1)
    name = service()
done(before=before, released=True)
"""


def release(expected: str, iface: str) -> dict:
    """{"before": service name before, "released": True when released now}; raises RuntimeError on failure."""
    try:
        res = subprocess.run([load_settings()["python"], "-u", "-c", _SRC, iface or "", expected],
                             capture_output=True, text=True, timeout=40.0)
    except subprocess.TimeoutExpired:
        raise RuntimeError("进入调试模式没有完成：40 秒内没有返回") from None
    out = (res.stdout or "") + (res.stderr or "")
    for line in reversed(out.splitlines()):
        if line.startswith("MOTION_RESULT "):
            result = json.loads(line.split(" ", 1)[1])
            if result.get("error"):
                raise RuntimeError(result["error"])
            return result
    raise RuntimeError(f"进入调试模式失败：程序没有正常结束（{out.strip()[-200:] or '无输出'}）")
