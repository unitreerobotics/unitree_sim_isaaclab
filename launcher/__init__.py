# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Unitree Sim Launcher: one local web tool for

* starting a simulation (pick the task by robot / end effector / scene),
* creating tasks from a scene USD + robot + end effector (tools/create_usd_task.py),
* connecting the real robot (DDS domain 0) and the simulation (DDS domain 1) to measure and calibrate the
  systematic error between them (robots/sysid),
* connecting agents (MCP server ``launcher/mcp_server.py`` / HTTP API) to the simulation and the real robot.

Start it with ``python launcher.py`` (see ``launcher/README.md``).
"""

__version__ = "1.0.0"
