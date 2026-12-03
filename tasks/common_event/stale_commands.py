# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Robot commands received before a reset must not be applied after it (see G1RobotDDS.discard_commands)."""


def discard_robot_commands() -> int:
    """Tell every DDS object that keeps a last command to forget it; returns how many did."""
    n = 0
    try:
        from dds.dds_master import dds_manager

        for obj in list(getattr(dds_manager, "objects", {}).values()):
            f = getattr(obj, "discard_commands", None)
            if callable(f):
                f()
                n += 1
    except Exception as e:  # noqa: BLE001 - no DDS (replay, tests): nothing to forget
        print(f"[stale_commands] not discarded ({type(e).__name__}: {e})")
    return n


def discard_stale_robot_commands(env, env_ids):
    """Event (mode "reset"), installed for every task by sim_main."""
    discard_robot_commands()
