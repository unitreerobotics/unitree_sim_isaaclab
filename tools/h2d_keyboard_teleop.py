#!/usr/bin/env python3
# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
Keyboard teleoperation test for the simulated Unitree H2-D (base, lift, waist pitch, head, arms, Dex1 grippers).

It talks to the simulator over the same DDS topics as the real robot / unirobot (DDS domain 1):

    base      rt/cmd_vel_no_limit   (geometry_msgs/Twist: linear.x, angular.z)
    lift      rt/cmd_hispeed        (geometry_msgs/Point32: z = speed command in [-1, 1])
    waist     rt/waistpitchcmd      (unitree_hg/MotorCmd: q = waist pitch, flexion (bending forward) positive)
    arms      rt/lowcmd             (unitree_hg/LowCmd: motors 15..28)
    head      rt/lowcmd             (motors 29 = pitch (positive = up), 30 = yaw)
    grippers  rt/dex1/{left,right}/cmd (unitree_go/MotorCmds: q in [0 closed, 5.4 open]; wired externally)
    state     rt/lowstate, rt/hispeed_state, rt/agv/odom, rt/waistpitchstate, rt/dex1/*/state

Start the simulator first:

    python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-H2D-Dex1-Joint --enable_dex1_dds --robot_type h2d

then, in another terminal (same conda env, it needs unitree_sdk2py and pynput):

    python tools/h2d_keyboard_teleop.py

Keys (hold to move):
    W / S        base forward / backward          A / D   base turn left / right
    R / F        lift up / down                   SPACE   stop the base and the lift
    T / G        waist pitch forward / back (the real waist moves slowly, ~0.24 rad/s at most)
    Q / E        head yaw left / right            Y / H   head up / down
    Arms: the hand (tool point between the fingers) is moved in the waist frame, the arm joints
    are solved by inverse kinematics (tools/arm_ik.py, h2d.urdf):
    I / K        hand forward / backward          J / L   hand left / right
    U / O        hand up / down
    [ / ]        roll  (about forward axis)       ; / '   pitch (about left axis)
    , / .        yaw   (about up axis)
    TAB          switch hand: left / right / both (mirrored)     P   arms / waist / head back to the start pose
    Z / X        left gripper close / open        C / V   right gripper close / open
    ESC          quit
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(1, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from arm_ik import CartesianArms  # noqa: E402
from teleop_sync import RESYNC_MSG, SimWatch  # noqa: E402
from g1d_keyboard_teleop import (  # noqa: E402
    BASE_V,
    BASE_W,
    GRIPPER_RANGE,
    GRIPPER_RATE,
    RATE_HZ,
    Keyboard,
    cartesian_keys,
    clamp,
)
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.default import (  # noqa: E402
    geometry_msgs_msg_dds__Point32_,
    geometry_msgs_msg_dds__Twist_,
    unitree_go_msg_dds__MotorCmd_,
    unitree_hg_msg_dds__LowCmd_,
    unitree_hg_msg_dds__MotorCmd_,
)
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import Point32_, Twist_  # noqa: E402
from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_  # noqa: E402
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_, MotorCmd_, MotorState_  # noqa: E402
from unitree_sdk2py.utils.crc import CRC  # noqa: E402

H2D_URDF = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets", "urdf", "h2d_description", "h2d.urdf")
ARM_BASE_LINK = "waist_pitch_link"
HEAD_PITCH, HEAD_YAW = 29, 30
NUM_MOTORS = 31  # lowcmd motors used: arms 15..28, head 29 / 30
TCP_OFFSET = (0.165, 0.0, 0.0)  # tool point between the Dex1 fingers, in <side>_wrist_yaw_link
# limits of the real robot's joint model (DDS convention): waist pitch (flexion positive), head
WAIST_PITCH_LIMITS = (0.0, 2.0)
LIMITS = {HEAD_PITCH: (-0.5236, 0.83775), HEAD_YAW: (-1.7453, 1.7453)}
WAIST_RATE = 0.2  # rad/s (the real waist profile speed is ~0.24 rad/s)
HEAD_RATE = 0.5  # rad/s


class H2DKeyboardTeleop:
    def __init__(self, domain: int, interface: str | None):
        if interface:
            ChannelFactoryInitialize(domain, interface)
        else:
            ChannelFactoryInitialize(domain)
        self.crc = CRC()
        self.lowcmd_pub = ChannelPublisher("rt/lowcmd", LowCmd_)
        self.lowcmd_pub.Init()
        self.vel_pub = ChannelPublisher("rt/cmd_vel_no_limit", Twist_)
        self.vel_pub.Init()
        self.lift_pub = ChannelPublisher("rt/cmd_hispeed", Point32_)
        self.lift_pub.Init()
        self.pitch_pub = ChannelPublisher("rt/waistpitchcmd", MotorCmd_)
        self.pitch_pub.Init()
        self.grip_pub = {s: ChannelPublisher(f"rt/dex1/{s}/cmd", MotorCmds_) for s in ("left", "right")}
        for p in self.grip_pub.values():
            p.Init()

        self.lowstate = self.height = self.odom = self.pitch_state = None
        self.grip_state = {"left": None, "right": None}
        self.mode_machine = 0
        self.sim = SimWatch()
        ChannelSubscriber("rt/lowstate", LowState_).Init(self._on_lowstate, 1)
        ChannelSubscriber("rt/hispeed_state", Point32_).Init(lambda m: setattr(self, "height", m), 1)
        ChannelSubscriber("rt/agv/odom", Odometry_).Init(lambda m: setattr(self, "odom", m), 1)
        ChannelSubscriber("rt/waistpitchstate", MotorState_).Init(lambda m: setattr(self, "pitch_state", m), 1)
        for s in ("left", "right"):
            ChannelSubscriber(f"rt/dex1/{s}/state", MotorStates_).Init(lambda m, s=s: self.grip_state.__setitem__(s, m), 1)

        self.q = [0.0] * NUM_MOTORS  # lowcmd targets
        self.waist_pitch = 0.0
        self.grip = {"left": GRIPPER_RANGE[1], "right": GRIPPER_RANGE[1]}
        self.arms = None
        self.start = (0.0, 0.0, 0.0)

    def _on_lowstate(self, msg):
        self.sim.on_state(msg)  # simulator (re)start detection (tools/teleop_sync.py)
        self.lowstate = msg
        self.mode_machine = msg.mode_machine

    def wait_for_sim(self, timeout=10.0):
        print("waiting for the simulator (rt/lowstate) ...")
        t0 = time.time()
        while self.lowstate is None and time.time() - t0 < timeout:
            time.sleep(0.05)
        if self.lowstate is None:
            print("no rt/lowstate received - is sim_main.py running with --robot_type h2d? Commanding once it is there.")
            self.arms = CartesianArms(self.q[15:29], TCP_OFFSET, H2D_URDF, base_link=ARM_BASE_LINK)
        else:
            self.sync_from_state()
            print("connected.")

    def sync_from_state(self):
        """Targets = the simulator's current pose (start, and after a simulator restart) so nothing jumps."""
        for i in list(range(15, 29)) + [HEAD_PITCH, HEAD_YAW]:
            self.q[i] = float(self.lowstate.motor_state[i].q)
        if self.pitch_state is not None:
            self.waist_pitch = float(self.pitch_state.q)
        for s in ("left", "right"):
            st = self.grip_state[s]
            if st is not None and len(st.states):
                self.grip[s] = clamp(float(st.states[0].q), *GRIPPER_RANGE)
        self.arms = CartesianArms(self.q[15:29], TCP_OFFSET, H2D_URDF, base_link=ARM_BASE_LINK)
        self.start = (self.waist_pitch, self.q[HEAD_PITCH], self.q[HEAD_YAW])
        self.sim.synced()

    # ------------------------------------------------------------------ publishing
    def publish(self, v, w, lift):
        if not self.sim.ready():
            return  # no simulator (or a new one not synced yet): command nothing
        msg = unitree_hg_msg_dds__LowCmd_()
        msg.mode_pr = 0
        msg.mode_machine = self.mode_machine
        for i in list(range(15, 29)) + [HEAD_PITCH, HEAD_YAW]:
            m = msg.motor_cmd[i]
            m.mode, m.q, m.dq, m.tau, m.kp, m.kd = 1, float(self.q[i]), 0.0, 0.0, 60.0, 1.5
        msg.crc = self.crc.Crc(msg)
        self.lowcmd_pub.Write(msg)

        pm = unitree_hg_msg_dds__MotorCmd_()
        pm.q = float(self.waist_pitch)
        self.pitch_pub.Write(pm)
        t = geometry_msgs_msg_dds__Twist_()
        t.linear.x, t.angular.z = float(v), float(w)
        self.vel_pub.Write(t)
        p = geometry_msgs_msg_dds__Point32_()
        p.z = float(lift)
        self.lift_pub.Write(p)
        for s, pub in self.grip_pub.items():
            g = MotorCmds_()
            g.cmds = [unitree_go_msg_dds__MotorCmd_()]
            g.cmds[0].q = float(self.grip[s])
            g.cmds[0].kp, g.cmds[0].kd = 5.0, 0.05
            pub.Write(g)

    # ------------------------------------------------------------------ control
    def step(self, held, once, dt):
        if self.sim.needs_sync():
            self.sync_from_state()
            print(RESYNC_MSG)
        for k in once:
            if k == "tab":
                self.arms.cycle_side()
            elif k == "p":
                self.arms.reset()
                self.waist_pitch, self.q[HEAD_PITCH], self.q[HEAD_YAW] = self.start

        v = (BASE_V if "w" in held else 0.0) - (BASE_V if "s" in held else 0.0)
        w = (BASE_W if "a" in held else 0.0) - (BASE_W if "d" in held else 0.0)
        lift = (1.0 if "r" in held else 0.0) - (1.0 if "f" in held else 0.0)
        if "space" in held:
            v = w = lift = 0.0

        def axis(pos, neg):
            return (1 if pos in held else 0) - (1 if neg in held else 0)

        self.waist_pitch = clamp(self.waist_pitch + axis("t", "g") * WAIST_RATE * dt, *WAIST_PITCH_LIMITS)
        self.q[HEAD_YAW] = clamp(self.q[HEAD_YAW] + axis("q", "e") * HEAD_RATE * dt, *LIMITS[HEAD_YAW])
        self.q[HEAD_PITCH] = clamp(self.q[HEAD_PITCH] + axis("y", "h") * HEAD_RATE * dt, *LIMITS[HEAD_PITCH])

        dpos, drot = cartesian_keys(held)
        self.arms.step(dpos, drot, dt)
        self.q[15:29] = self.arms.q_arms()

        for s, close_k, open_k in (("left", "z", "x"), ("right", "c", "v")):
            dg = ((1 if open_k in held else 0) - (1 if close_k in held else 0)) * GRIPPER_RATE * dt
            self.grip[s] = clamp(self.grip[s] + dg, *GRIPPER_RANGE)
        return v, w, lift

    def status(self, v, w, lift):
        h = f"{self.height.y:.3f}m" if self.height is not None else "  -  "
        if self.odom is not None:
            p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
            od = f"x={p.x:+.2f} y={p.y:+.2f} yaw={math.degrees(2 * math.atan2(q.z, q.w)):+6.1f}"
        else:
            od = "-"
        ws = f"{self.pitch_state.q:+.2f}" if self.pitch_state is not None else "-"
        tcp = self.arms.tcp_position("right" if self.arms.side == "right" else "left")
        return (
            f"\r base v={v:+.2f} w={w:+.2f} | odom {od} | lift cmd={lift:+.0f} h={h} | "
            f"waist pitch cmd={self.waist_pitch:+.2f} state={ws} | head p={self.q[HEAD_PITCH]:+.2f} y={self.q[HEAD_YAW]:+.2f} | "
            f"hand {self.arms.side} tcp=({tcp[0]:+.2f},{tcp[1]:+.2f},{tcp[2]:+.2f}) | "
            f"grip L={self.grip['left']:.1f} R={self.grip['right']:.1f}   "
        )


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--domain", type=int, default=1, help="DDS domain id (the simulator uses 1)")
    ap.add_argument("--interface", type=str, default=None, help="network interface for DDS (default: auto)")
    args = ap.parse_args()

    print("Keys (hold to move)" + __doc__.partition("Keys (hold to move)")[2])
    teleop = H2DKeyboardTeleop(args.domain, args.interface)
    teleop.wait_for_sim()
    kb = Keyboard()
    print(f"keyboard backend: {kb.backend}. Press ESC to quit.\n")
    dt = 1.0 / RATE_HZ
    try:
        last = time.time()
        while not kb.quit:
            now = time.time()
            held, once = kb.snapshot()
            v, w, lift = teleop.step(held, once, now - last)
            last = now
            teleop.publish(v, w, lift)
            sys.stdout.write(teleop.status(v, w, lift))
            sys.stdout.flush()
            time.sleep(max(0.0, dt - (time.time() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):  # leave the base and the lift stopped
            teleop.publish(0.0, 0.0, 0.0)
            time.sleep(0.02)
        kb.close()
        print("\nbye")


if __name__ == "__main__":
    main()
