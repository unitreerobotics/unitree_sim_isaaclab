# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Simulator (re)start detection for the keyboard teleop scripts (tools/*_keyboard_teleop.py).

A teleop script keeps its own joint targets and publishes them continuously. When the simulator is restarted (or
another task is started) while the script keeps running, the new robot starts at the task's default pose; commanding
the targets of the previous session would move it there at once (e.g. turn the waist by 90 deg). So:

* the script commands nothing while there is no rt/lowstate (no simulator);
* rt/lowstate after a gap of more than STATE_GAP s, or with a smaller tick, is a new simulator: the script takes its
  targets from that state again (``sync_from_state``) before it commands anything;
* a script started without a simulator syncs when the first rt/lowstate arrives.

Usage in a teleop class::

    self.sim = SimWatch()
    ChannelSubscriber("rt/lowstate", LowState_).Init(self._on_lowstate, 1)   # _on_lowstate calls self.sim.on_state(msg)
    ...
    def publish(self):
        if not self.sim.ready():
            return
    def step(self, ...):
        if self.sim.needs_sync():
            self.sync_from_state()          # ends with self.sim.synced()
"""

from __future__ import annotations

import time

STATE_GAP = 1.0  # [s] without rt/lowstate: no simulator; state after such a gap = a new simulator


class SimWatch:
    def __init__(self, gap: float = STATE_GAP):
        self.gap = gap
        self.time = 0.0  # arrival of the last rt/lowstate
        self.tick = None
        self.resync = True  # not synced to a simulator yet

    def on_state(self, msg) -> None:
        now = time.time()
        tick = getattr(msg, "tick", None)
        if self.time and (now - self.time > self.gap or (tick is not None and self.tick is not None and tick < self.tick)):
            self.resync = True
        self.time, self.tick = now, tick

    def fresh(self) -> bool:
        """A simulator is publishing rt/lowstate."""
        return self.time > 0.0 and time.time() - self.time <= self.gap

    def needs_sync(self) -> bool:
        return self.resync and self.fresh()

    def synced(self) -> None:
        self.resync = False

    def ready(self) -> bool:
        """Commands may be published: a simulator is there and the targets were taken from its state."""
        return self.fresh() and not self.resync


RESYNC_MSG = "\nsimulator (re)started: targets taken from its current pose"
