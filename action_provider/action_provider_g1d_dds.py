# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""DDS action provider for the Unitree G1-D (wheeled base + lift column + G1 upper body, Dex1 grippers).

Same DDS interface as the real G1-D (xr_teleoperate ``mobile-teleop``), so the teleoperation client
drives the simulated robot unchanged:

* rt/lowcmd (``g129`` DDS object): motors 15..28 -> arm joints, motor 12 -> waist yaw (torso_Joint).
  Waist commands are only applied once a lowcmd was received.
  The arm joints (and the waist yaw, ``PD_EXTRA``) behave like the real motors (``MOTOR_PD``):
  torque = kp * (q - q_joint) + kd * (dq - dq_joint) + tau
  with the kp / kd / dq / tau of the lowcmd itself (e.g. unirobot: G1-D 80 / 40, its gravity compensation as tau),
  clipped to the motor torque limit (URDF effort); a slot that is not enabled (mode != 1) is passive like a disabled
  motor. Until the first lowcmd the arms hold their pose with the configured drive gains. What the real joints have on
  top (identified with the launcher's arm excitation, ``SYSID.joints``, robots/sysid): command delay, rotor inertia
  (PhysX armature), viscous / Coulomb friction (PhysX joint friction), a bias torque and a gravity scale error.
* Waist pitch (Yaw_Joint): rt/waistpitchcmd (``g1d_waist_pitch``, unitree_hg MotorCmd_) like the real G1-D
  flagship. Enabled (mode 1, kp > 0) it is a motor like the arms (``WAIST_PITCH_PD``): the command's kp / kd become
  the joint drive gains (unirobot: 500 / 12), q / dq the targets, tau the feed-forward (clipped to the URDF torque
  limit), and the joint carries the gravity load of the upper body (arm_gravity.py), so it sags like the real one
  when the gravity is not compensated. Without a command / disabled it is held stiffly at its target (like the
  vendor motion control holds it). Until that topic is received, lowcmd motor 13 (xr_teleoperate layout) is used
  when it is enabled (mode 1), so a lowcmd that leaves it unused does not move the waist.
* Dex1 grippers, wired to the body like on the real G1-D / R1-A7-D: lowcmd motors 31 (left) / 33 (right), motor q in
  [0 closed, 5.4 open], used when the slot is enabled (mode 1 and kp > 0); they take precedence over
* rt/dex1/*/cmd (``dex1``, "external" wiring): the DDS object delivers the G1 Dex1 joint range [-0.02 open,
  0.024 closed]; it is mapped to the G1-D finger travel [0.041 open, 0 closed] and applied to both fingers.
* rt/cmd_hispeed (``g1d_mobile``): lift speed command z in [-1, 1] is integrated into the lift height
  target (both stages extend equally, 0 .. 0.42 m in total).
* rt/cmd_vel_no_limit (``g1d_mobile``): linear.x / angular.z set the base velocity (forward along the
  heading / yaw rate) through the response of the real robot (``SYSID``, robots/sysid/: dead time, acceleration /
  deceleration limits, first-order lag; the G1-D values are identified on the real robot). The floating base
  hovers 3 mm above the floor and is velocity-controlled every control step (height and tilt are held), so it
  follows that velocity and is stopped by obstacles. The published odometry lags the motion like the real one.
* The simulated lift height and the actual base odometry are published back through ``g1d_mobile``
  (rt/hispeed_state, rt/slamware_ros_sdk_server_node/odom).

* Dex3 hands (G1-D with the Dex3 URDF, ``--enable_dex3_dds``): the ``dex3`` DDS object (rt/dex3/left|right/cmd) delivers
  7 joint positions per hand (thumb 0-2, middle 0-1, index 0-1, same as the G1 Dex3) that are applied directly.
* Dex2-5 tendon hands (robot with the Dex2-5 URDF, e.g. R1-A7-D; no extra flag): torque motors of the body lowcmd,
  31 / 32 (left fingers, thumb) and 33 / 34 (right fingers, thumb), see action_provider/dex2_5_torque.py.

Actions are sent relative to the action term's default offset (``use_default_offset=True``).
"""

import math
import time
from typing import Optional

import torch

from action_provider.action_base import ActionProvider
from action_provider.arm_gravity import ArmGravity
from action_provider.base_response import AxisResponseSim, DelayLine
from action_provider.dex2_5_torque import Dex2_5TorqueHands
from dds.dds_master import dds_manager
from robots.sysid import ALIGN as _SYSID_ALIGN
from robots.sysid.g1d import G1D_SYSID


def sysid_align() -> bool:
    return _SYSID_ALIGN
from robots.unitree_g1d import (
    G1D_LIFT_JOINTS,
    G1D_LIFT_STAGE_MAX,
    G1D_WAIST_PITCH_JOINT,
    G1D_WAIST_YAW_JOINT,
)
from tasks.common_observations.dex2_5_state import has_dex2_5
from tasks.common_observations.g1d_state import (
    DEX1_LOWCMD_SLOTS,
    ARM_JOINTS,
    G1D_DEX3_JOINTS,
    dex1_motor_to_g1d_finger,
    g1_dex1_to_g1d_finger,
)

_ARM_DDS_OFFSET = 15


def _yaw_of(q_xyzw: torch.Tensor) -> float:
    x, y, z, w = (float(v) for v in q_xyzw)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class G1DDDSActionProvider(ActionProvider):
    """G1-D provider. Wheeled robots with the same structure (e.g. R1-A7-D) subclass it and override the
    class attributes below (joint names / lowcmd slots / lift / mobile DDS object)."""

    ROBOT = "G1-D"
    LOWCMD_EXTRA = {G1D_WAIST_YAW_JOINT: 12}  # joint -> lowcmd motor (besides the arms)
    PD_EXTRA = {G1D_WAIST_YAW_JOINT: 12}  # LOWCMD_EXTRA joints driven like the arm motors (MOTOR_PD): the waist yaw
    LOWCMD_GATED = {G1D_WAIST_PITCH_JOINT: 13}  # like LOWCMD_EXTRA, but only applied while the slot is enabled (mode 1)
    WAIST_PITCH_DDS = "g1d_waist_pitch"  # DDS object with get_waist_pitch_command(); None: no separate pitch topic
    WAIST_PITCH_JOINT = G1D_WAIST_PITCH_JOINT
    LIFT_JOINTS = G1D_LIFT_JOINTS
    LIFT_STAGE_MAX = G1D_LIFT_STAGE_MAX
    MOBILE_DDS = "g1d_mobile"  # DDS object with get_mobile_command() / write_mobile_state(); None: base / lift fixed
    LIFT_MAX_TOTAL = None  # column soft limit [m]; None: LIFT_STAGE_MAX * number of stages
    BASE_HOLD_GAIN = 0.5  # planar pose hold of the base: fraction of the pose error corrected per control step
    BASE_HOLD_LEAD = (0.02, 0.05)  # [m, rad] while driving the held pose leads the base by at most this (obstacles)
    LIFT_ZERO = 0.0  # sum of the lift joint positions at lift height 0 (H2-D: -0.45, the joint is 0 at its highest position)
    WAIST_PITCH_SIGN = 1.0  # waist pitch DDS q = sign * joint position
    WAIST_PITCH_MAX_SPEED = None  # [rad/s] speed of the real waist pitch profile; None: the target is applied at once
    # the waist pitch command is a motor command (mode 1, kp / kd / tau, G1-D flagship): drive the joint like the arm
    # motors, with the upper body's gravity load. False: position target only (H2-D: a q-only position profile)
    WAIST_PITCH_PD = True
    # held (no enabled command, like the vendor motion control holds it): these gains with gravity compensation
    # (moderate: the published torque of a 1e5 drive is mere numerical noise)
    WAIST_PITCH_HOLD_GAINS = (2000.0, 80.0)
    DEX1_LOWCMD_SLOTS = DEX1_LOWCMD_SLOTS  # Dex1 grippers wired to the body lowcmd (side -> motor); {}: external wiring only
    # Dex1 range conversions: G1 Dex1 joint range [-0.02 open, 0.024 closed] (rt/dex1/*) / motor q [0 closed, 5.4 open] -> finger
    FINGER_FROM_G1_DEX1 = staticmethod(g1_dex1_to_g1d_finger)
    FINGER_FROM_MOTOR = staticmethod(dex1_motor_to_g1d_finger)
    # real-robot response of the base / lift (one module per robot in robots/sysid)
    SYSID = G1D_SYSID
    # arm joints: PD + feed-forward with the gains / torques of the lowcmd, like the real motors (False: position
    # targets only, with the stiff configured drive gains)
    MOTOR_PD = True
    # arm joints carry their weight (the kinematically carried base leaves them weightless, see arm_gravity.py)
    ARM_GRAVITY = True

    def __init__(self, env, args_cli):
        super().__init__(f"{type(self).__name__}")
        self.env = env
        device = str(env.device)
        self._device = device
        self.robot_dds = dds_manager.get_object("g129")
        names = list(env.scene["robot"].data.joint_names)
        self._dex3 = "left_hand_thumb_0_joint" in names  # Dex3 hands instead of the Dex1 grippers
        self._dex2_5 = has_dex2_5(names)  # Dex2-5 tendon hands: torque motors on lowcmd 31..34
        self._dex1 = not (self._dex3 or self._dex2_5)
        hand = "Dex3 hands" if self._dex3 else "Dex2-5 hands" if self._dex2_5 else "Dex1 grippers"
        self.gripper_dds = dds_manager.get_object("dex1") if args_cli.enable_dex1_dds and self._dex1 else None
        self.dex3_dds = dds_manager.get_object("dex3") if args_cli.enable_dex3_dds and self._dex3 else None
        self.mobile_dds = dds_manager.get_object(self.MOBILE_DDS) if self.MOBILE_DDS else None
        self.pitch_dds = dds_manager.get_object(self.WAIST_PITCH_DDS) if self.WAIST_PITCH_DDS else None
        self._pitch_topic_seen = False
        self._start_time = time.time()  # ignore commands left in the (named) shared memory by an earlier run
        if args_cli.enable_inspire_dds or (args_cli.enable_dex3_dds and not self._dex3):
            print(f"[{self.name}] {self.ROBOT} has {hand}; "
                  f"{'--enable_inspire_dds' if args_cli.enable_inspire_dds else '--enable_dex3_dds'} is ignored")
        if not self._dex1 and args_cli.enable_dex1_dds:
            print(f"[{self.name}] {self.ROBOT} has {hand}; --enable_dex1_dds is ignored "
                  f"({'use --enable_dex3_dds' if self._dex3 else 'the hands are lowcmd motors 31..34'})")

        self.robot = robot = env.scene["robot"]
        idx = {n: i for i, n in enumerate(names)}
        self._arm_target = torch.tensor([idx[n] for n in ARM_JOINTS], dtype=torch.long, device=device)
        self._arm_source = torch.arange(_ARM_DDS_OFFSET, _ARM_DDS_OFFSET + len(ARM_JOINTS), device=device)
        # motors driven like the real ones: the arms (lowcmd 15..28) and PD_EXTRA (waist yaw)
        self._pd_names = list(ARM_JOINTS) + list(self.PD_EXTRA)
        self._pd_slots = list(range(_ARM_DDS_OFFSET, _ARM_DDS_OFFSET + len(ARM_JOINTS))) + list(self.PD_EXTRA.values())
        self._pd_target = torch.tensor([idx[n] for n in self._pd_names], dtype=torch.long, device=device)
        self._arm_limit = robot.data.joint_effort_limits.torch[0].index_select(0, self._pd_target).float().to(device)
        self._arm_gains = None  # (kp, kd) last written to the simulation
        self._arm_ff = torch.zeros(len(self._pd_names), device=device)  # lowcmd feed-forward torque of the motors
        self._arm_gravity = None
        if self.ARM_GRAVITY:
            try:
                self._arm_gravity = ArmGravity(robot, self._pd_target, self.name)
            except Exception as e:  # noqa: BLE001
                print(f"[{self.name}] arm gravity load not available ({e}): the arms are almost weightless")
        self._waist = {idx[j]: slot for j, slot in self.LOWCMD_EXTRA.items()}
        self._waist_gated = {idx[j]: slot for j, slot in self.LOWCMD_GATED.items()}
        self._pitch_id = idx[self.WAIST_PITCH_JOINT] if self.pitch_dds else None
        self._pitch_pd = None  # waist pitch motor (WAIST_PITCH_PD), see _apply_pitch_motor
        self._pitch_cmd = None
        if self.WAIST_PITCH_PD and self._pitch_id is not None:
            try:
                pid = torch.tensor([self._pitch_id], dtype=torch.long, device=device)
                grav = ArmGravity(robot, pid, self.name)
                m = grav.model
                limit = float(m.effortLimit[m.idx_vs[m.getJointId(self.WAIST_PITCH_JOINT)]]) or 1e9
                self._pitch_pd = {"ids": pid, "gravity": grav, "limit": limit, "hold": self.WAIST_PITCH_HOLD_GAINS, "gains": None,
                                  "fric": getattr(self.SYSID, "waist_pitch", None), "fric_set": None}
                if self._pitch_pd["fric"] is not None:
                    f = self._pitch_pd["fric"]
                    print(f"[{self.name}] waist pitch friction (robots/sysid): {f.coulomb:g} N·m + {f.coulomb_load:g} x |gravity torque|, "
                          f"bias {f.bias:g} N·m")
            except Exception as e:  # noqa: BLE001
                print(f"[{self.name}] waist pitch motor model not available ({e}): position target only")
        self._lift_ids = [idx[j] for j in self.LIFT_JOINTS]
        if self._dex3:
            self._hand_ids = torch.tensor([idx[n] for n in G1D_DEX3_JOINTS], dtype=torch.long, device=device)  # left 7, right 7
            self._fingers = {}
        elif self._dex2_5:
            self._fingers = {}
        else:
            self._fingers = {
                side: torch.tensor([idx[f"{side}_dex1_finger_joint_1"], idx[f"{side}_dex1_finger_joint_2"]], dtype=torch.long, device=device)
                for side in ("left", "right")
            }

        self._torque_hands = Dex2_5TorqueHands(robot, self.name) if self._dex2_5 else None

        term = env.action_manager.get_term("joint_pos")
        self._offset = torch.as_tensor(term._offset, device=device).reshape(-1, len(names))[0].float()
        self._scale = torch.as_tensor(term._scale, device=device).float()
        self._dt = float(env.step_dt)
        self._env_ids = torch.tensor([0], device=device)
        self._last_episode_step = None
        self._replay_cmds = None  # in-process replay source (align_optimize): overrides robot_dds
        self._replay_idx = 0
        self._init_joint_sysid()  # needs _dt / _env_ids
        print(
            f"[{self.name}] DDS initialized: arms + waist + "
            f"{('Dex3 hands' + (' (rt/dex3)' if self.dex3_dds else ' (no --enable_dex3_dds: held open)')) if self._dex3 else 'Dex2-5 hands (torque, lowcmd 31/32 + 33/34)' if self._dex2_5 else ('dex1 gripper (lowcmd 31/33)' if self.DEX1_LOWCMD_SLOTS else 'dex1 gripper (external)')}"
            f"{' + rt/dex1' if self.gripper_dds else ''}"
            f"{' + rt/waistpitchcmd' if self.pitch_dds else ''}"
            f"{' + mobile base / lift' if self.mobile_dds else ' (base / lift held: ' + (f'no {self.MOBILE_DDS} DDS object' if self.MOBILE_DDS else 'no mobile DDS interface yet') + ')'}"
        )

    # ------------------------------------------------------------------ helpers
    def _reset_targets(self):
        """(Re)start from the default pose, e.g. after an environment reset."""
        data = self.robot.data
        self._targets = data.default_joint_pos.torch[0].clone().float().to(self._device)
        self._lift_height = float(sum(self._targets[i] for i in self._lift_ids)) - self.LIFT_ZERO
        root = data.root_link_pose_w.torch[0].clone().to(self._device)  # odom frame origin = pose after reset
        self._home_pos = root[:3].clone()
        self._home_yaw = _yaw_of(root[3:7])
        # hover 3 mm above the resting height: the wheels / casters do not touch the floor, the base is
        # carried by the velocity controller below (no wheel slip / friction effects)
        self._base_z = float(root[2]) + 0.003
        self._base_hold = None  # held base pose (x, y, yaw), set at the first base step (see _apply_base)
        # real-robot response (robots/sysid): commanded -> actual base / lift velocity, delayed published state
        sysid = self.SYSID
        print(f"[{self.name}] real-robot alignment (robots/sysid): " + ("on" if sysid_align() else
              "OFF (UNITREE_SIM_ALIGN=0): ideal base / lift response, modelled joints"))
        self._linear = AxisResponseSim(sysid.linear, self._dt)
        self._angular = AxisResponseSim(sysid.angular, self._dt)
        self._lift_speed = AxisResponseSim(sysid.lift, self._dt)
        self._state_delay = DelayLine(sysid.odom_latency, self._dt)
        self._stall_time, self._stall_dir = 0.0, 0  # column stall protection
        if self._torque_hands:
            self._torque_hands.reset()

    def _apply_lift(self, cmd, now):
        """Integrate the rt/cmd_hispeed speed command into the lift height target."""
        h_speed = 0.0
        max_speed = self.SYSID.lift_max_speed
        if cmd and now - cmd.get("height_stamp", 0.0) < self.SYSID.cmd_timeout:
            h_speed = max(-1.0, min(1.0, float(cmd.get("height_speed", 0.0)))) * max_speed
        h_speed = self._lift_speed.step(h_speed)
        jp = self.robot.data.joint_pos.torch[0]
        actual = float(sum(jp[i] for i in self._lift_ids)) - self.LIFT_ZERO
        # stall protection: commanded but (almost) not moving for > 0.5 s (e.g. the hands pressed onto the table)
        # -> lock that direction until the opposite direction is commanded (do not keep pushing into the obstacle)
        sign = (h_speed > 0) - (h_speed < 0)
        if self._stall_dir and sign == -self._stall_dir:
            self._stall_dir, self._stall_time = 0, 0.0
        if self._stall_dir and sign == self._stall_dir:
            h_speed = 0.0
            self._lift_speed.reset()
            self._lift_height = actual
        else:
            actual_v = float(sum(self.robot.data.joint_vel.torch[0][i] for i in self._lift_ids))
            # only judge once the (slew-limited) command is at least half the maximum speed
            commanded = abs(h_speed) >= 0.5 * max_speed
            moving = abs(actual_v) >= 0.2 * abs(h_speed)
            self._stall_time = self._stall_time + self._dt if (commanded and not moving) else 0.0
            if self._stall_time > 0.5:
                self._stall_dir, self._stall_time = sign, 0.0
                print(f"[{self.name}] lift stalled ({'up' if sign > 0 else 'down'}), direction locked")
        target = self._lift_height + h_speed * self._dt
        if h_speed != 0.0:  # do not let the target run away from the (velocity-limited) column
            target = min(max(target, actual - 0.01), actual + 0.01)
        top = self.LIFT_MAX_TOTAL if self.LIFT_MAX_TOTAL is not None else self.LIFT_STAGE_MAX * len(self._lift_ids)
        self._lift_height = min(max(target, 0.0), top)
        for i in self._lift_ids:
            self._targets[i] = (self._lift_height + self.LIFT_ZERO) / len(self._lift_ids)

    def _apply_base(self, cmd, now):
        """Drive the base with the rt/cmd_vel_no_limit twist.

        The root link velocity is set every control step: the commanded forward / yaw velocity, plus
        corrections that keep the base at its hover height and upright. Physics integrates it, so the
        base is stopped by obstacles (e.g. the table) instead of being pushed through them.
        """
        v = w = 0.0
        if cmd and now - cmd.get("move_stamp", 0.0) < self.SYSID.cmd_timeout:
            v, w = float(cmd.get("lin_x", 0.0)), float(cmd.get("ang_z", 0.0))
        v, w = self._linear.step(v), self._angular.step(w)
        pose = self.robot.data.root_link_pose_w.torch[0]
        z = float(pose[2])
        px, py = float(pose[0]), float(pose[1])
        x, y, qz, qw = (float(c) for c in pose[3:7])
        yaw = _yaw_of(pose[3:7])
        # Planar pose hold, like the real base whose stopped wheels keep it in place: the held pose integrates the
        # (response-filtered) command and the base is steered back onto it. Writing only the commanded velocity
        # left the pose unanchored: what the forces between two velocity writes moved (e.g. the reaction of the
        # arms' gravity load) stayed, and a standing robot crept away (2026-11-25: 12 cm / 6 deg in 220 s into a
        # supermarket shelf). The hold never leads the base by more than BASE_HOLD_LEAD (blocked by an obstacle:
        # no wind-up pushing into it).
        if self._base_hold is None:
            self._base_hold = [px, py, yaw]
        hx, hy, hyaw = self._base_hold
        hyaw += w * self._dt
        hx += v * math.cos(hyaw) * self._dt
        hy += v * math.sin(hyaw) * self._dt
        if abs(v) > 1e-6 or abs(w) > 1e-6:
            # only while driving: the hold may not run ahead of a blocked base. Standing still the hold never
            # moves - whatever pushes the base (arm reactions, contacts) is pulled back completely.
            lead_xy, lead_yaw = self.BASE_HOLD_LEAD
            ex, ey = hx - px, hy - py
            d = math.hypot(ex, ey)
            if d > lead_xy:
                hx, hy = px + ex * lead_xy / d, py + ey * lead_xy / d
            eyaw = math.atan2(math.sin(hyaw - yaw), math.cos(hyaw - yaw))
            if abs(eyaw) > lead_yaw:
                hyaw = yaw + math.copysign(lead_yaw, eyaw)
        self._base_hold = [hx, hy, hyaw]
        # tilt error: rotation from the current orientation to upright with the same yaw (small angles)
        roll = math.atan2(2.0 * (qw * x + y * qz), 1.0 - 2.0 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * y - qz * x))))
        k = 1.0 / (2.0 * self._dt)  # converge in ~2 control steps
        cy, sy = math.cos(yaw), math.sin(yaw)
        wx_b, wy_b = -k * roll, -k * pitch
        kh = self.BASE_HOLD_GAIN / self._dt  # pose hold: a fraction of the error per control step
        e_yaw = math.atan2(math.sin(hyaw - yaw), math.cos(hyaw - yaw))
        vel = torch.tensor(
            [[v * cy + kh * (hx - px), v * sy + kh * (hy - py), k * (self._base_z - z),
              cy * wx_b - sy * wy_b, sy * wx_b + cy * wy_b, w + kh * e_yaw]],
            device=self._device,
        )
        self.robot.write_root_link_velocity_to_sim_index(root_velocity=vel, env_ids=self._env_ids)

    def _publish_mobile_state(self):
        """Lift height / speed and base odometry (actual simulated motion, in the odom frame)."""
        data = self.robot.data
        jp, jv = data.joint_pos.torch[0], data.joint_vel.torch[0]
        height = float(sum(jp[i] for i in self._lift_ids)) - self.LIFT_ZERO
        height_speed = float(sum(jv[i] for i in self._lift_ids))
        pose = data.root_link_pose_w.torch[0]
        dx, dy = float(pose[0] - self._home_pos[0]), float(pose[1] - self._home_pos[1])
        c, s = math.cos(self._home_yaw), math.sin(self._home_yaw)
        yaw = _yaw_of(pose[3:7])
        rel_yaw = math.atan2(math.sin(yaw - self._home_yaw), math.cos(yaw - self._home_yaw))
        lin = data.root_link_lin_vel_w.torch[0]
        v = float(lin[0]) * math.cos(yaw) + float(lin[1]) * math.sin(yaw)
        w = float(data.root_link_ang_vel_w.torch[0, 2])
        # publish the state of SYSID.odom_latency ago (the lift state with it, both come from the base computer)
        state = self._state_delay((height, height_speed, c * dx + s * dy, -s * dx + c * dy, rel_yaw, v, w))
        self.mobile_dds.write_mobile_state(*state)

    def _init_joint_sysid(self):
        """Real-joint properties of SYSID.joints (robots/sysid): rotor inertia and friction into PhysX once, the
        command delay (control steps per joint), bias / gravity scale for the effort (see _apply_arm_effort)."""
        js = getattr(self.SYSID, "joints", None) or {}
        n = len(self._pd_names)
        self._jd_steps = [max(0, int(round(float(getattr(js.get(nm), "delay", 0.0) or 0.0) / self._dt))) for nm in self._pd_names]
        self._cmd_hist = []  # delayed lowcmd values of the motors: list of (q, dq, tau, kp, kd)
        self._set_joint_params(js)
        have = [nm for nm in self._pd_names if nm in js]
        if have:
            print(f"[{self.name}] real-joint properties (robots/sysid, {len(have)}/{n} joints): delay "
                  f"{max(self._jd_steps) * self._dt * 1000:.0f} ms max, armature / friction / bias / gravity scale applied")

    def _set_joint_params(self, js: dict):
        """(Re)apply armature / friction / bias / gravity-scale of ``js`` to the running simulation. ``js`` maps a
        joint name to a JointSysID (``SYSID.joints``) or a plain {param: value} dict (``align_optimize``); the command
        delay is not changed here."""
        def _raw(obj, k):
            if obj is None:
                return None
            return obj.get(k) if isinstance(obj, dict) else getattr(obj, k, None)

        def _val(obj, k):
            return float(_raw(obj, k) or 0.0)

        def _static(obj):  # JointSysID.static None (or absent) means "= coulomb"
            s = _raw(obj, "static")
            c = _val(obj, "coulomb")
            # PhysX rejects static < dynamic friction (the joint then keeps no friction at all); the identification
            # can give a static value slightly below the Coulomb one
            return max(float(s), c) if s is not None else c

        get = lambda k: torch.tensor([_val(js.get(nm), k) for nm in self._pd_names], device=self._device)  # noqa: E731
        self._jd_bias, self._jd_gscale = get("bias"), get("gravity_scale")
        robot, ids = self.robot, self._pd_target
        robot.write_joint_armature_to_sim_index(armature=get("armature").unsqueeze(0), joint_ids=ids, env_ids=self._env_ids)
        stat = torch.tensor([_static(js.get(nm)) for nm in self._pd_names], device=self._device).unsqueeze(0)
        robot.write_joint_friction_coefficient_to_sim_index(joint_friction_coeff=stat, joint_dynamic_friction_coeff=get("coulomb").unsqueeze(0),
                                                           joint_viscous_friction_coeff=get("viscous").unsqueeze(0),
                                                           joint_ids=ids, env_ids=self._env_ids)

    def set_replay_commands(self, cmds):
        """In-process command source for the end-to-end optimisation: a list of motor-cmd dicts
        (positions / velocities / torques / kp / kd / modes, each a 35-motor list). When set, ``get_action`` reads the
        next frame from here instead of rt/lowcmd."""
        self._replay_cmds = cmds
        self._replay_idx = 0
        self._cmd_hist = []  # the delayed commands of a previous run must not leak into this one

    def _apply_arm_motors(self, mc):
        """The motors like the real ones: the lowcmd's kp / kd become the joint drive gains (written to the simulation
        when they change), its q / dq / tau the targets / feed-forward torque (tau clipped to the torque limit; the
        drive force is limited to it by the actuator), each delayed by the joint's identified command delay.
        Disabled slots (mode != 1): no gains, no torque."""
        n = len(self._pd_slots)

        def slots(key, default):
            v = mc.get(key) or []
            return [float(v[i]) if i < len(v) else default for i in self._pd_slots]

        dev = self._device
        on = torch.tensor([1.0 if int(m) == 1 else 0.0 for m in slots("modes", 1)], device=dev)
        cur = (torch.tensor(slots("positions", 0.0), device=dev), torch.tensor(slots("velocities", 0.0), device=dev) * on,
               torch.tensor(slots("torques", 0.0), device=dev) * on, torch.tensor(slots("kp", 0.0), device=dev).clamp(min=0.0) * on,
               torch.tensor(slots("kd", 0.0), device=dev).clamp(min=0.0) * on)
        depth = max(self._jd_steps) if self._jd_steps else 0
        self._cmd_hist.append(cur)
        del self._cmd_hist[:-(depth + 1)]
        if depth:  # per joint: the command of jd_steps control steps ago (the oldest one until the history is full)
            pick = [self._cmd_hist[max(0, len(self._cmd_hist) - 1 - k)] for k in self._jd_steps]
            cur = tuple(torch.stack([pick[i][f][i] for i in range(n)]) for f in range(5))
        q, dq, tau, kp, kd = cur
        tau = torch.maximum(torch.minimum(tau, self._arm_limit), -self._arm_limit)
        self._targets[self._pd_target] = q
        gains = (tuple(round(v, 4) for v in kp.tolist()), tuple(round(v, 4) for v in kd.tolist()))
        robot = self.robot
        if gains != self._arm_gains:
            robot.write_joint_stiffness_to_sim_index(stiffness=kp.unsqueeze(0), joint_ids=self._pd_target, env_ids=self._env_ids)
            robot.write_joint_damping_to_sim_index(damping=kd.unsqueeze(0), joint_ids=self._pd_target, env_ids=self._env_ids)
            first = self._arm_gains is None
            self._arm_gains = gains
            fmt = lambda g: " ".join(f"{v:g}" for v in g[:7])  # noqa: E731  (left arm; the right one alike)
            extra = f", waist kp {gains[0][14]:g} kd {gains[1][14]:g}" if n > 14 else ""
            print(f"[{self.name}] arm motor gains {'from rt/lowcmd' if first else 'changed'}: kp [{fmt(gains[0])}], "
                  f"kd [{fmt(gains[1])}] (left arm){extra}" + ("" if on.all() else f", {int(n - on.sum())} slots disabled"))
        robot.actuators.target_command.set_velocity_index(value=dq.unsqueeze(0), joint_ids=self._pd_target, env_ids=self._env_ids)
        self._arm_ff = tau

    def _apply_arm_effort(self):
        """Motor efforts: the feed-forward torque, the gravity load (arm_gravity.py) and the identified bias / gravity
        scale error of the real joints (every step)."""
        effort = self._arm_ff
        if self._arm_gravity is not None:
            try:
                g = self._arm_gravity.torque()
                load = -g - self._jd_bias - self._jd_gscale * g
            except Exception as e:  # noqa: BLE001
                print(f"[{self.name}] arm gravity load disabled ({e})")
                self._arm_gravity, load = None, None
            if load is not None:
                effort = effort + load
                extra = torch.zeros(len(self.robot.data.joint_names), device=self._device)
                extra[self._pd_target] = load
                old = getattr(self.robot, "_sim_extra_joint_effort", None)
                if old is not None and self._pitch_pd is not None:  # the waist pitch load (_apply_pitch_motor)
                    extra[self._pitch_id] = old[self._pitch_id]
                self.robot._sim_extra_joint_effort = extra  # not motor torque: removed from the published tau_est
        self.robot.actuators.target_command.set_effort_index(value=effort.unsqueeze(0), joint_ids=self._pd_target, env_ids=self._env_ids)

    def _apply_pitch_motor(self):
        """The waist pitch as a motor (WAIST_PITCH_PD): enabled -> the command's gains, velocity target and
        feed-forward; otherwise held stiffly at its target (the configured gains). Both carry the upper body's gravity
        load, so the published tau_est is the torque holding it (like the real motor's)."""
        pp = self._pitch_pd
        if pp is None:
            return
        cmd = self._pitch_cmd
        on = bool(cmd) and int(cmd.get("mode", 1)) == 1 and float(cmd.get("kp", 0.0)) > 0.0
        robot, ids = self.robot, pp["ids"]
        gains = (round(float(cmd["kp"]), 4), round(float(cmd.get("kd", 0.0)), 4)) if on else pp["hold"]
        if gains != pp["gains"]:
            robot.write_joint_stiffness_to_sim_index(stiffness=torch.tensor([[gains[0]]], device=self._device), joint_ids=ids, env_ids=self._env_ids)
            robot.write_joint_damping_to_sim_index(damping=torch.tensor([[gains[1]]], device=self._device), joint_ids=ids, env_ids=self._env_ids)
            print(f"[{self.name}] waist pitch " + (f"motor: kp {gains[0]:g} kd {gains[1]:g} (rt/waistpitchcmd), upper body gravity load"
                                                   if on else "held at its target (no enabled rt/waistpitchcmd)"))
            pp["gains"] = gains
        try:
            g = float(pp["gravity"].torque()[0])
        except Exception as e:  # noqa: BLE001
            print(f"[{self.name}] waist pitch gravity load disabled ({e})")
            self._pitch_pd = None
            return
        f = pp["fric"]
        load = -g - (f.bias if f is not None else 0.0)
        if f is not None:  # load dependent transmission friction (PhysX joint friction, updated when it changes)
            fc = f.coulomb + f.coulomb_load * abs(g)
            if pp["fric_set"] is None or abs(fc - pp["fric_set"]) > 0.25:
                c = torch.tensor([[fc]], device=self._device)
                robot.write_joint_friction_coefficient_to_sim_index(joint_friction_coeff=c, joint_dynamic_friction_coeff=c,
                                                                   joint_viscous_friction_coeff=torch.tensor([[f.viscous]], device=self._device),
                                                                   joint_ids=ids, env_ids=self._env_ids)
                pp["fric_set"] = fc
        s = self.WAIST_PITCH_SIGN
        # held: compensated like the vendor control does (tau = gravity torque), so it does not sag
        tau = max(-pp["limit"], min(pp["limit"], s * float(cmd.get("tau", 0.0)))) if on else -load
        dq = s * float(cmd.get("dq", 0.0)) if on else 0.0
        robot.actuators.target_command.set_velocity_index(value=torch.tensor([[dq]], device=self._device), joint_ids=ids, env_ids=self._env_ids)
        robot.actuators.target_command.set_effort_index(value=torch.tensor([[tau + load]], device=self._device), joint_ids=ids, env_ids=self._env_ids)
        extra = getattr(robot, "_sim_extra_joint_effort", None)
        if extra is None:
            extra = robot._sim_extra_joint_effort = torch.zeros(len(robot.data.joint_names), device=self._device)
        extra[self._pitch_id] = load  # not motor torque: removed from the published tau_est

    # ------------------------------------------------------------------ main
    def reset(self):
        self._last_episode_step = None  # the next step starts from the default pose again (_reset_targets)

    def get_action(self, env) -> Optional[torch.Tensor]:
        try:
            step = int(env.episode_length_buf[0])
            if self._last_episode_step is None or step < self._last_episode_step:
                self._reset_targets()  # first call or the environment was reset
            self._last_episode_step = step

            internal_grippers = {}  # side -> Dex1 motor q from lowcmd motors 31 / 33
            hand_modes = hand_torques = None  # lowcmd modes / torques for the Dex2-5 torque motors
            mc = None
            if self._replay_cmds is not None:  # in-process replay source (align_optimize): overrides robot_dds
                if self._replay_idx < len(self._replay_cmds):
                    mc = self._replay_cmds[self._replay_idx]
                    self._replay_idx += 1
            elif self.robot_dds:
                cmd = self.robot_dds.get_robot_command()
                if cmd and "motor_cmd" in cmd:
                    mc = cmd["motor_cmd"]
            if mc:
                positions = mc["positions"]
                modes = mc.get("modes") or [1] * len(positions)
                kps = mc.get("kp") or [0.0] * len(positions)
                slots = list(self._waist.values()) + list(self._waist_gated.values())
                n = max([_ARM_DDS_OFFSET + len(ARM_JOINTS)] + [slot + 1 for slot in slots])
                if len(positions) >= n:
                    q = torch.tensor(positions[:n], dtype=torch.float32, device=self._device)
                    self._targets.index_copy_(0, self._arm_target, q.index_select(0, self._arm_source))
                    if self.MOTOR_PD:
                        try:
                            self._apply_arm_motors(mc)
                        except Exception as e:  # never block the teleoperation: fall back to position targets
                            self.MOTOR_PD = False
                            print(f"[{self.name}] arm motor PD disabled ({e}); arms follow the position targets only")
                    for j, slot in self._waist.items():
                        if not (self.MOTOR_PD and slot in self.PD_EXTRA.values()):  # PD motors: delayed, set above
                            self._targets[j] = q[slot]
                    if not self._pitch_topic_seen:
                        for j, slot in self._waist_gated.items():
                            if modes[slot] == 1:
                                self._targets[j] = q[slot]
                hand_modes, hand_torques = modes, mc.get("torques")
                for side, slot in (self.DEX1_LOWCMD_SLOTS.items() if self._dex1 else []):
                    if slot < len(positions) and modes[slot] == 1 and kps[slot] > 0.0:
                        internal_grippers[side] = positions[slot]
            if self.pitch_dds:
                cmd = self.pitch_dds.get_waist_pitch_command()
                if cmd and "q" in cmd and float(cmd.get("stamp", 0.0)) >= self._start_time:
                    if not self._pitch_topic_seen:
                        print(f"[{self.name}] waist pitch commanded through rt/waistpitchcmd (lowcmd motor 13 ignored)")
                    self._pitch_topic_seen = True
                    goal = self.WAIST_PITCH_SIGN * float(cmd["q"])
                    self._pitch_cmd = cmd
                    if self._pitch_pd is not None and not (int(cmd.get("mode", 1)) == 1 and float(cmd.get("kp", 0.0)) > 0.0):
                        # motor disabled: its q means nothing; held where it is (the target set when it got disabled)
                        if self._pitch_pd["gains"] != self._pitch_pd["hold"]:
                            self._pitch_pd["hold_q"] = float(self.robot.data.joint_pos.torch[0, self._pitch_id])
                        goal = self._pitch_pd.get("hold_q", float(self._targets[self._pitch_id]))
                    if self.WAIST_PITCH_MAX_SPEED:  # the real waist pitch follows a speed-limited profile
                        cur, step = float(self._targets[self._pitch_id]), self.WAIST_PITCH_MAX_SPEED * self._dt
                        goal = cur + max(-step, min(step, goal - cur))
                    self._targets[self._pitch_id] = goal
            if self.gripper_dds:
                cmd = self.gripper_dds.get_gripper_command()
                if cmd:
                    for side in ("left", "right"):
                        p = cmd.get(f"{side}_gripper_cmd", {}).get("positions", [])
                        if p and side not in internal_grippers:
                            self._targets[self._fingers[side]] = float(self.FINGER_FROM_G1_DEX1(float(p[0])))
            if self.dex3_dds:
                hand_cmds = self.dex3_dds.get_hand_commands()
                if hand_cmds:
                    left = hand_cmds.get("left_hand_cmd", {}).get("positions", [])
                    right = hand_cmds.get("right_hand_cmd", {}).get("positions", [])
                    if len(left) >= 7 and len(right) >= 7:
                        q = torch.tensor(list(left[:7]) + list(right[:7]), dtype=torch.float32, device=self._device)
                        self._targets[self._hand_ids] = q
            for side, q_motor in internal_grippers.items():
                self._targets[self._fingers[side]] = self.FINGER_FROM_MOTOR(q_motor)
            if self._torque_hands:
                self._torque_hands.apply(self._targets, hand_modes, hand_torques)
            self._apply_arm_effort()
            self._apply_pitch_motor()
            # without a mobile DDS object the base is still held in place and the lift at its target
            cmd, now = (self.mobile_dds.get_mobile_command() if self.mobile_dds else None), time.time()
            self._apply_lift(cmd, now)
            self._apply_base(cmd, now)
            if self.mobile_dds:
                self._publish_mobile_state()
            return ((self._targets - self._offset) / self._scale).unsqueeze(0)
        except Exception as e:
            print(f"[{self.name}] Get DDS action failed: {e}")
            return None

    def cleanup(self):
        try:
            for dds in (self.robot_dds, self.gripper_dds, self.dex3_dds, self.mobile_dds, self.pitch_dds):
                if dds:
                    dds.stop_communication()
        except Exception as e:
            print(f"[{self.name}] Clean up DDS resources failed: {e}")
