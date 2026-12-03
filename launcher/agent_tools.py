# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Tools for agents: the same functions the UI uses, with JSON schemas. Served at ``POST /api/agent/call`` and as an
MCP server (launcher/mcp_server.py).

Real robot (DDS domain 0): agents can read its state and camera images. Driving its base / lift needs the setting
"allow agents to drive the real robot" (off by default, Agent page) and is capped in speed and duration; joint
commands are never sent to the real robot.
"""

from __future__ import annotations

import base64
import collections
import json
import math
import time
import uuid

import numpy as np

from launcher import base_clearance as bc
from launcher import body_envelope as be
from launcher import calib, catalog, task_builder
from launcher import camera as cammod
from launcher import robot_profiles as P
from launcher.config import load_settings
from launcher.dds_link import list_recordings
from launcher.errors import ApiError, classify


class AgentTools:
    def __init__(self, services):
        self.s = services  # launcher.server.Services: jobs, sim, link
        self.log = collections.deque(maxlen=200)
        self.tools = {}
        self._define()

    # ------------------------------------------------------------------ helpers
    def _ensure_link(self, robot: str | None = None, ee: str | None = None):
        """DDS worker for the running simulator's robot (keeps a configured real-robot interface)."""
        link = self.s.link
        st = self.s.sim.status()
        cfg = link.config or {}
        # the simulator's robot only while it runs (status() keeps the last job's robot after it stopped)
        sim_robot = st.get("robot") if st.get("running") else None
        if robot is None and link.connected and cfg.get("real_iface") and (sim_robot is None or sim_robot == cfg.get("robot")):
            return link  # a real-robot connection made on the calibration page: never switched implicitly
        robot = robot or sim_robot or cfg.get("robot")
        ee = ee if ee is not None else (st.get("end_effector") if sim_robot == robot else None)
        if robot is None:
            raise RuntimeError("没有运行的仿真，也没有指定 robot")
        sim_iface = self.s.sim.dds_iface() if sim_robot else (cfg.get("sim_iface") or "")
        if (link.connected and cfg.get("robot") == robot and (ee is None or cfg.get("end_effector") == ee)
                and (cfg.get("sim_iface") or "") == sim_iface):
            return link
        if link.connected and cfg.get("real_iface"):
            # the real robot is connected (calibration page): a reconnect for another robot / end effector would cut
            # its connection (and any running calibration activity) and talk to it with the wrong robot model
            want = f"{robot}" + (f" / {ee}" if ee else "")
            raise ApiError("CONTROL_CONFLICT",
                           f"真机已按 {cfg.get('robot')} / {cfg.get('end_effector') or '-'} 连接（网卡 {cfg.get('real_iface')}），"
                           f"而这次操作需要 {want}（{'正在运行的仿真' if sim_robot == robot else '请求指定'}）。为避免切断真机连接，"
                           "不自动重连：请先在“真机校准”页断开真机，或运行与真机相同机器人的仿真",
                           {"connected_robot": cfg.get("robot"), "connected_end_effector": cfg.get("end_effector"),
                            "requested_robot": robot, "requested_end_effector": ee})
        real = load_settings()["real"]
        iface = cfg.get("real_iface") or (real.get("interface") if real.get("robot") == robot else "")
        link.connect(robot, ee if ee is not None else cfg.get("end_effector", ""), real_iface=iface or "",
                     sim_iface=sim_iface)
        time.sleep(0.6)  # first snapshot
        return link

    def _side(self, target: str) -> dict:
        snap = (self.s.link.snapshot or {}).get("sides", {})
        if target not in snap:
            raise RuntimeError("未连接" + ("真机（在“真机校准”页选择网卡并连接）" if target == "real" else "仿真"))
        return snap[target]

    def _need_state(self, target: str) -> dict:
        """The side's snapshot; INVALID_SIM_STATE with the reason when no robot state arrives (dead DDS link)."""
        side = self._side(target)
        if side.get("problem"):
            raise ApiError("INVALID_SIM_STATE", side["problem"])
        return side

    def _arm_hold(self) -> str:
        """Who holds the arms now - reported with every tool that moves something else, so an agent notices when
        the TCP goals are no longer held (a session that ended: the arm joints only keep their last command)."""
        link = self.s.link
        reach = ((link.snapshot or {}).get("activities") or {}).get("reach")
        if reach:
            text = f"move_ee session: {reach.get('phase')}"
            off = {k: v for k, v in (reach.get("goal_err") or {}).items() if v[0] > 15.0 or v[1] > 6.0}
            if off:
                text += (" - but OFF the goal: " + ", ".join(f"{k} {v[0]:g} mm / {v[1]:g} deg" for k, v in off.items())
                         + " (the goal is not reachable at the present body posture; the arm stays as close as it can)")
            return text
        end = getattr(link, "last_reach_end", None)
        if end and end.get("reason"):
            why = {"stale": "the robot state was lost", "conflict": "another program published rt/lowcmd",
                   "estop": "emergency stop"}.get(end["reason"], end["reason"])
            return (f"NOT held by move_ee: its session ended {time.time() - end['time']:.0f} s ago ({why}); the arm "
                    "joints keep their last command and move with the body - send move_ee again to hold TCP goals")
        return "not held by move_ee (no session): the arm joints keep their last command"

    def _motor_index(self, robot: str, key) -> int:
        if isinstance(key, int) or str(key).isdigit():
            return int(key)
        for i, n in P.get_robot(robot)["motors"].items():
            if n == key:
                return i
        raise ValueError(f"未知关节 {key}；可用: {', '.join(P.get_robot(robot)['motors'].values())}")

    # ------------------------------------------------------------------ tool definitions
    def _define(self):
        T = self._tool
        T("list_tasks", "List simulation tasks, optionally filtered by robot (g129, h1_2, g1d, r1a7d, r17a, h2d), "
          "end effector (dex1, dex3, inspire, dex2_5, o6) or a text query.",
          {"robot": {"type": "string"}, "end_effector": {"type": "string"}, "query": {"type": "string"}},
          self.list_tasks)
        T("launch_sim", "Start the Isaac Sim simulation of a task (one at a time). Returns at once; use wait_sim_ready. "
          "options: device (cpu|cuda), display (window|stream), view_camera, render_fps, cameras (list), mode "
          "(teleop|replay|generate), file_path, sim_align (on|off: real-robot alignment of G1-D / H2-D / R1-A7-D, robots/sysid; default on), "
          "dds_iface (network interface of the simulator's DDS; default: chosen by the DDS library = a real NIC, so "
          "other machines reach the simulator; \"lo\": this machine only - not cut off when a cable is pulled or an "
          "address changes).",
          {"task": {"type": "string"}, "options": {"type": "object"}}, self.launch_sim, required=["task"])
        T("wait_sim_ready", "Wait until the simulation runs (or failed). First start can take minutes.",
          {"timeout": {"type": "number", "default": 300}}, self.wait_sim_ready)
        T("stop_sim", "Stop the running simulation.", {}, self.stop_sim)
        T("sim_status", "Status of the simulation (phase, task, errors) and the last log lines.",
          {"lines": {"type": "integer", "default": 20}}, self.sim_status)
        T("get_robot_state", "Joint positions (by name), base velocity / odometry / lift height and hand states of "
          "the simulated (target=sim, DDS domain 1) or real robot (target=real, DDS domain 0).",
          {"target": {"type": "string", "enum": ["sim", "real"], "default": "sim"}}, self.get_robot_state)
        T("get_camera_image", "JPEG image of a camera (head, left_wrist, right_wrist) of the simulation or the real "
          "robot (its image server address is set on the calibration page). A stereo head camera gives ONE image "
          "with the left and right eye side by side; get_camera_info tells the layout, the intrinsics and where "
          "each camera is. info=true (simulation) returns that geometry with the image, read in the same call "
          "(`camera_info`; `camera_moving` true when the camera moved meanwhile: wait and take it again) - use it "
          "for every image you measure in, so that image and geometry belong together.",
          {"target": {"type": "string", "enum": ["sim", "real"], "default": "sim"},
           "camera": {"type": "string", "enum": list(cammod.CAMERAS), "default": "head"},
           "info": {"type": "boolean", "default": False}}, self.get_camera_image)
        T("locate_point", "3D point (robot base frame) from pixels: the geometry of get_camera_info applied for you. "
          "observations: [{view, pixel}] - `view` is one entry of `views` of get_camera_info / get_camera_image("
          "info=true) (its K, pose_base, x_offset), `pixel` [u, v] in the FULL image as you see it. Two or more "
          "observations of the same point (the two eyes of the head camera; or the wrist camera from two gripper "
          "positions 3 - 5 cm apart while the base and the object stand still) are intersected; one observation "
          "needs `plane_z` (height of a horizontal plane in the base frame the point lies on, e.g. a table top). "
          "Returns the point, how far the rays miss each other (ray_gap_mm: more than a few mm means the pixels are "
          "not the same point) and shift_per_pixel_mm (how far the result moves when a pixel is off by one: your "
          "accuracy). Know what you marked: the centre of the image of an object seen from above is a point of its "
          "visible surface, not its centre (a 7 cm apple: 1 - 2 cm above its centre), and a baseline parallel to "
          "the gripper's closing direction gives the position along that direction best. The head stereo pair "
          "(baseline 6 cm) is good to about 1 - 2 cm at 0.5 m and 5 cm at 1 m: use it to find things, the wrist "
          "camera to grasp them. Pure calculation, nothing moves.",
          {"observations": {"type": "array", "minItems": 1, "items": {"type": "object", "properties": {
               "view": {"type": "object"},
               "pixel": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}},
               "required": ["view", "pixel"]}},
           "plane_z": {"type": "number"}}, self.locate_point, required=["observations"])
        T("get_camera_info", "Geometry of the robot's cameras NOW, from the ROBOT'S OWN data (camera calibration file "
          "for the intrinsics and the lens distortion, the URDF and the joint positions on DDS for where each camera "
          "is - nothing is read from the simulator, the same works on the real robot), to turn pixels into 3D points: "
          "per image (head, "
          "left_wrist, right_wrist) its views - one per eye, with the pixel offset of the view inside the image, "
          "width / height, the intrinsic matrix K and the camera pose in the robot base frame (and the env frame): "
          "position [m] and quat_xyzw of the optical frame (x right, y down, z = viewing direction). The poses follow "
          "the lift, waist and arm joints, so read them again after the robot moved. A point seen at pixel (u, v) "
          "of a view lies on the ray pos + s * R(quat) @ inv(K) @ [u - x_offset, v, 1]; two views (stereo, or the "
          "same camera from two robot poses) give the point - but the lens distortion (`distortion`, strong on the "
          "wrist cameras: tens of pixels away from the image centre) must be removed from the pixel first: use "
          "locate_point, which does both.",
          {"camera": {"type": "string", "enum": list(cammod.CAMERAS) + ["all"], "default": "all"}},
          self.get_camera_info)
        T("reset_sim", "Reset the simulation: kind=object (task objects; in a USD scene task every movable prop of the "
          "scene - goods, fruit, baskets - goes back to where it rested at start, the robot stays where it is) or "
          "all (robot and objects). With `seed` the environment is reset through the simulation API with that seed "
          "(reproducible episode; robot, objects and scene props).",
          {"kind": {"type": "string", "enum": ["object", "all"], "default": "object"},
           "seed": {"type": "integer"}}, self.reset_sim)
        T("move_base", "Drive the mobile base / lift (G1-D, R1-A7-D, H2-D) for `duration` s (at most 10 per call): "
          "linear [m/s], angular [rad/s], lift [-1..1]. The call returns when the motion is over, with `moved` (what "
          "the odometry / lift actually did: forward, left, yaw, lift) and the new base state. Simulator: `duration` "
          "is ROBOT time like move_ee (the simulator may run slower than real time: linear 0.2 for 2 s moves about "
          "0.4 m, minus the acceleration ramps). target=real only if the user allowed it on the Agent page (capped; "
          "wall-clock time).",
          {"target": {"type": "string", "enum": ["sim", "real"], "default": "sim"},
           "linear": {"type": "number", "default": 0}, "angular": {"type": "number", "default": 0},
           "lift": {"type": "number", "default": 0}, "duration": {"type": "number", "default": 1.0},
           "force": {"type": "boolean", "default": False,
                     "description": "send even if another program (teleoperation) publishes base commands"}},
          self.move_base)
        T("check_base_clearance", "Clearance of the mobile base from obstacles the robot SEES: nothing moves. "
          "obstacles: points in the base frame [m] (x forward, y left) from locate_point - measure the things "
          "around the base with the head stereo pair (several points per object: its near side, its corners); "
          "radius optional per point. footprint (optional): half extents [m] of the body envelope from the odometry "
          "origin, front / back / left / right. Without it the robot's outline is taken from its URDF meshes over the "
          "joint limits of the arms and waist (the largest envelope, so any pose is covered). Returns the gap to the nearest obstacle surface (nearest_gap), how "
          "far the base may go forward / backward before an obstacle reaches the outline + margin (forward_free, "
          "backward_free; null = nothing in that direction), and turn_gap (the turning circle: a turn is clear when "
          "it is >= margin). A camera measurement is only as good as the points: an obstacle that was not marked "
          "is not in the list. Use before drive_base.",
          {"obstacles": {"type": "array", "items": {"type": "object"}},
           "robot": {"type": "string", "enum": list(be.URDFS),
                     "description": "its body outline comes from the URDF (default: the connected robot if any)"},
           "footprint": {"type": "object", "properties": {k: {"type": "number"} for k in bc.FOOTPRINT_KEYS},
                         "required": list(bc.FOOTPRINT_KEYS),
                         "description": "override the URDF outline [m]"},
           "margin": {"type": "number", "default": 0.10, "description": "m kept between the body and an obstacle"}},
          self.check_base_clearance, required=["obstacles"])
        T("drive_base", "Drive the simulated base a DISTANCE / to a HEADING, closed loop on its odometry (move_base "
          "only applies a velocity for a time; this repeats it until the base is there). turn [rad]: relative "
          "rotation (left positive), or yaw [rad]: absolute odometry heading; then forward [m] straight ahead "
          "(negative: backwards). Either part may be left out. The base only drives along its heading: to go "
          "sideways turn, drive, turn back. Stops and reports `blocked` when the base runs into something (back "
          "off before anything else). Result: the final odometry, `moved` (forward / left / yaw actually "
          "travelled) and `error` (what is left). Typical accuracy 1 - 2 cm / 0.02 rad. Hold the arms with move_ee "
          "before driving. Simulation only. SAFETY: pass `obstacles` (points measured with locate_point, base frame "
          "NOW - measure again after any move) whenever anything is near "
          "the base: the forward part is cut short of the obstacles (`clipped`, margin kept), and a turn that would "
          "sweep an obstacle is not started (`blocked`). Without them nothing is checked. A cut or blocked drive is "
          "reported `reached: false`: look again before the next move.",
          {"forward": {"type": "number", "default": 0.0}, "turn": {"type": "number"}, "yaw": {"type": "number"},
           "tolerance": {"type": "number", "default": 0.015, "description": "m, forward"},
           "yaw_tolerance": {"type": "number", "default": 0.02, "description": "rad"},
           "obstacles": {"type": "array", "items": {"type": "object"},
                         "description": "points in the base frame [m] (see check_base_clearance); [] = none seen"},
           "footprint": {"type": "object", "properties": {k: {"type": "number"} for k in bc.FOOTPRINT_KEYS},
                         "required": list(bc.FOOTPRINT_KEYS),
                         "description": "override the body outline [m]; default: the robot's URDF outline"},
           "margin": {"type": "number", "default": 0.10, "description": "m kept between the body and an obstacle"}},
          self.drive_base)
        T("set_joint_positions", "Move joints of the SIMULATED robot to positions [rad] over `duration` s; other "
          "joints hold. Keys: joint names (see get_robot_state) or motor indices. Not available for the real robot. "
          "While move_ee holds the arms, the other joints (waist, head, grippers) can still be moved - they go "
          "through the move_ee session and the arms keep their TCP goals; arm joints then need release_arms first "
          "(without move_ee the arms are only held by a weak position hold and sag a little).",
          {"positions": {"type": "object"}, "duration": {"type": "number", "default": 1.5},
           "force": {"type": "boolean", "default": False}},
          self.set_joint_positions, required=["positions"])
        T("set_gripper", "Open / close the Dex1 grippers of the simulated robot: right / left = opening width "
          "between the finger pads [m] (0 = closed, larger than the gripper's full opening = fully open), or "
          "\"open\" / \"close\"; an arm left out keeps its opening. Works while move_ee holds the arms (they stay "
          "at their goals) and without it. Returns, per gripper, the commanded and the measured width after the "
          "fingers stopped, and `holding` = true when they stopped short of the command by more than 3 mm: "
          "something is between the fingers (a grasped object) - or they are blocked. To grasp: open wider than the "
          "object, move_ee the TCP onto it, set_gripper close, check `holding`, lift.",
          {"right": {"oneOf": [{"type": "number"}, {"type": "string", "enum": ["open", "close"]}]},
           "left": {"oneOf": [{"type": "number"}, {"type": "string", "enum": ["open", "close"]}]},
           "duration": {"type": "number", "default": 1.0, "description": "s for the motion"},
           "wait": {"type": "boolean", "default": True, "description": "return after the fingers stopped"}},
          self.set_gripper)
        # ---- arm goals (two-arm reach policy over Unitree DDS: the same on the simulator and the robot)
        T("move_ee", "Move the arms' TCPs (grasp centre between the finger pads, x = approach axis) to goal poses with "
          "the learned two-arm reach policy (avoids the body, the other arm and the given obstacle boxes; no IK). "
          "The policy knows NOTHING ELSE of the scene and its path between two poses is not a straight line: give "
          "the things near the path (a basket, a shelf board, the table top) as `obstacles`, or go through a "
          "waypoint well above them, and descend onto an object along the approach axis in short steps. "
          "ASYNCHRONOUS like a ROS 2 action: returns a goal id at once (status accepted); poll get_goal, or pass "
          "wait=true to block until it ends. Statuses: executing -> succeeded (within the tolerance for `settle` s) | "
          "aborted (timeout, blocked arm, body posture outside the trained range, state lost) | canceled | preempted "
          "(a newer move_ee). A pose the arm cannot take at the present lift height / waist angle is aborted early "
          "as `stalled` (no progress for stall_timeout s) - the message and feedback.stalled.cause say what holds "
          "the arm: contact (it pushes against something in the scene: back off, approach differently) | obstacle "
          "(one of your boxes is in the way) | self_collision | other_arm | joint_limit | unreachable (change the "
          "approach direction, the lift, the waist or the base). The arm keeps a safety distance (about 3 cm) from "
          "the obstacle boxes: a box must NOT contain the place the gripper goes to (box only the rim / wall in "
          "the way, or leave the box out for the last approach) - such a goal is refused. Afterwards the arms HOLD (the goal, or where "
          "they are after an abort) until release_arms or the next goal; meanwhile set_gripper, move_base (base / "
          "lift) and set_joint_positions (waist) still work. tcp_offset [m] moves the commanded point along the "
          "approach axis from the default TCP (grasp centre between the pads): negative towards the finger roots, "
          "positive towards the tips, within the range reported as tcp.range_m (get_ee_pose; tcp.gripper there says "
          "where the finger pads and the fingertips are from the commanded point - grasp with the object's centre "
          "at the pad centre); one number for both "
          "arms or {right, left}; it stays until changed and get_ee_pose reports poses of that point. "
          "Times are ROBOT time (the simulator may run slower than real time). The real arm motion "
          "has the real robot's behaviour (gains, delays, gravity): expect mm-level errors, not exact poses. "
          "right / left: {pos [x,y,z] m, quat_xyzw} or 'hold' (omit: hold). frame: base (robot base = URDF root, "
          "x forward, z up; same on the robot) | env (simulator only: the task frame of sim_get_state / "
          "scene_get_objects). obstacles: boxes [{center [3], quat_xyzw [4], size [3] full extents}] in that frame "
          "(up to 8). Dex1 robots (G1-D, H2-D, R1-A7-D); target sim (the real robot is not enabled yet).",
          {"right": {"oneOf": [{"type": "string", "enum": ["hold"]}, {"type": "object", "properties": {
               "pos": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
               "quat_xyzw": {"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4}},
               "required": ["pos", "quat_xyzw"]}]}, "left": {"oneOf": [{"type": "string", "enum": ["hold"]}, {"type": "object", "properties": {
               "pos": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
               "quat_xyzw": {"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4}},
               "required": ["pos", "quat_xyzw"]}]},
           "frame": {"type": "string", "enum": ["base", "env"], "default": "base"},
           "obstacles": {"type": "array", "items": {"type": "object"}},
           "timeout": {"type": "number", "default": 10.0, "description": "robot-time seconds"},
           "tolerance_mm": {"type": "number", "default": 5.0}, "tolerance_deg": {"type": "number", "default": 2.0},
           "settle": {"type": "number", "default": 0.3},
           "wait": {"type": "boolean", "default": False}, "wait_timeout": {"type": "number", "default": 60.0,
                                                                          "description": "wall seconds"},
           "target": {"type": "string", "enum": ["sim", "real"], "default": "sim"},
           "max_follow_error": {"type": "number", "description": "rad; measured vs commanded arm joint -> abort (default 0.5)"},
           "tcp_offset": {"oneOf": [{"type": "number"}, {"type": "object", "properties": {
               "right": {"type": "number"}, "left": {"type": "number"}}}],
                          "description": "m along the approach axis from the default TCP; stays until changed"},
           "stall_timeout": {"type": "number", "description": "robot-time s without progress -> aborted as stalled "
                                                               "(default 2.5; 0: wait for the timeout)"},
           "trace": {"type": "boolean", "default": False, "description": "debug: record command / measured joints"}},
          self.move_ee)
        T("lower_until_contact", "Lower ONE TCP straight down in steps (the other arm holds) until something stops it: "
          "returns contact=true with the height where it touched and the last height it reached freely. Use it to "
          "put an object down on a surface (touch, then open the gripper, then retreat up / away) and to find a "
          "table or shelf top before a grasp. Each step is a move_ee goal, so the same safety layer and stall checks "
          "apply; a stop that is not a contact (joint limit, self collision, unreachable) is reported as such. "
          "pos [x,y,z] = the top of the descent (move there first); z_min = the lowest height it may go. "
          "step = metres per move (default 0.01).",
          {"arm": {"type": "string", "enum": ["right", "left"]},
           "pos": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
           "quat_xyzw": {"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4},
           "z_min": {"type": "number", "description": "lowest TCP height [m] to try"},
           "step": {"type": "number", "default": 0.01},
           "stall_timeout": {"type": "number", "default": 1.5}},
          self.lower_until_contact, required=["arm", "pos", "quat_xyzw", "z_min"])
        T("get_goal", "Status, feedback (TCP error per arm in mm / deg, robot time, real-time factor, safety-layer "
          "activity, clearances, TCP poses) and result of a move_ee goal (default: the latest). wait: block until the "
          "goal ends or `wait` wall seconds pass.",
          {"goal_id": {"type": "string"}, "wait": {"type": "number", "default": 0}}, self.get_goal)
        T("cancel_goal", "Cancel a move_ee goal (default / 'all': the active one): the arms hold where they are.",
          {"goal_id": {"type": "string"}}, self.cancel_goal)
        T("release_arms", "End the move_ee control of the arms (the simulated motors keep their last command; "
          "teleoperation / other tools may command them again).", {}, self.release_arms)
        T("check_reach", "Which of these TCP goal poses can move_ee reach at the PRESENT lift height / waist angles? "
          "Nothing moves. Use it before move_ee to choose among approach directions (the same grasp point with "
          "other rotations about the approach axis, tilted approaches), standoff heights and retreat points - the "
          "arm cannot take every hand orientation everywhere, and a pose 10 cm higher or closer to the body's centre "
          "line can be out of reach when the lift is low. poses: [{arm: right | left, pos [x,y,z], quat_xyzw}] (up "
          "to 256, each judged alone). Per pose: verdict ok | edge (may stop short) | unreachable (move_ee refuses "
          "it), and how far the model's nearest arm configuration is from the pose (pos_mm, rot_deg), with the "
          "joints at their limits. frame: base | env (simulator only). tcp_offset: judge for this offset instead of "
          "the one in use (nothing is changed). body: {lift [m], waist_pitch [rad], waist_yaw [rad]} - answer as if "
          "the body stood like that instead of how it stands now (nothing moves): use it to find the lift height / "
          "waist lean from which a target becomes reachable BEFORE moving the body (body_ranges in the answer are "
          "the limits). After the lift / waist / base really moved the answers change: ask again.",
          {"poses": {"type": "array", "items": {"type": "object", "properties": {
               "arm": {"type": "string", "enum": ["right", "left"], "default": "right"},
               "pos": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
               "quat_xyzw": {"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4}},
               "required": ["pos", "quat_xyzw"]}},
           "frame": {"type": "string", "enum": ["base", "env"], "default": "base"},
           "tcp_offset": {"oneOf": [{"type": "number"}, {"type": "object"}]},
           "body": {"type": "object", "properties": {"lift": {"type": "number"}, "waist_pitch": {"type": "number"},
                                                     "waist_yaw": {"type": "number"}}},
           "target": {"type": "string", "enum": ["sim", "real"], "default": "sim"}}, self.check_reach, required=["poses"])
        T("get_ee_pose", "Current TCP poses of both arms (the frames move_ee commands, including the tcp_offset in "
          "use: see `tcp`), plus lift height and waist angles. frame: base | env (simulator only).",
          {"frame": {"type": "string", "enum": ["base", "env"], "default": "base"},
           "target": {"type": "string", "enum": ["sim", "real"], "default": "sim"}}, self.get_ee_pose)
        # ---- simulation API (in the simulator process, sim_main.py --sim_api)
        T("sim_get_manifest", "Capabilities of the running simulation, from its configuration: articulation joints "
          "(names, limits, defaults), action space, cameras (size, intrinsics, mount), reward / termination terms, "
          "scene objects, timing, modes, reproducibility info.", {}, self.sim_get_manifest)
        T("sim_get_state", "Synchronous simulator state: articulation joint positions / velocities by joint name, robot "
          "root pose, object poses (task frame), rewards (step, per term, episode sums), terminations and success.",
          {"fields": {"type": "array", "items": {"type": "string", "enum": ["robot", "objects", "rewards",
                                                                           "terminations", "cameras",
                                                                           "scene_objects"]}}}, self.sim_get_state)
        T("sim_control", "pause / resume the real-time simulation, or switch the mode: stepped (advances only with "
          "sim_step; for reproducible experiments) or realtime (teleoperation / DDS at --step_hz).",
          {"action": {"type": "string", "enum": ["pause", "resume", "stepped", "realtime", "status"]}},
          self.sim_control, required=["action"])
        T("sim_step", "Stepped mode: advance n control steps (step_dt each, see manifest). Optional joint targets [rad] "
          "by articulation joint name (they stay until cleared / reset). until_done stops at a termination. Returns "
          "reward sum, terminations and the state after the steps.",
          {"n": {"type": "integer", "default": 1}, "targets": {"type": "object"},
           "until_done": {"type": "boolean", "default": False}}, self.sim_step)
        T("sim_set_joint_targets", "Set (or clear=true) joint position targets [rad] by articulation joint name, in "
          "real time or stepped mode. The joints move to the targets and hold them until cleared / reset / a mode "
          "switch (like the real motors hold their last command); joints without a target follow DDS / teleoperation. "
          "In real time the simulation keeps running meanwhile; poll sim_get_state to see the joints arrive.",
          {"targets": {"type": "object"}, "clear": {"type": "boolean", "default": False}}, self.sim_set_joint_targets)
        T("experiment_get_episode", "Episode id, seed, steps, episode reward sums and reproducibility information "
          "(git commit, Isaac Lab version, device).", {}, self.experiment_get_episode)
        T("scene_get_objects", "Ground-truth poses from the simulator (not from the cameras): the task objects (and "
          "their joints, e.g. drawers) and - with the simulation API - the movable props of a USD scene (goods on "
          "shelves, fruit, baskets, ...), nearest to the robot first, with their position in the env frame and in "
          "the robot base frame. query: text in the name; radius: only within this distance of the robot [m]; "
          "limit: at most this many props (default 40). Works without the simulation API too (task objects only, "
          "from the rt/sim_state DDS topic, world frame).",
          {"query": {"type": "string"}, "radius": {"type": "number"}, "limit": {"type": "integer", "default": 40}},
          self.scene_get_objects)
        T("task_get_reward", "Current reward (per term and episode sums) and termination / success of the task.", {},
          self.task_get_reward)
        T("emergency_stop", "Stop every command stream of the launcher and send zero base commands.", {},
          self.emergency_stop)
        T("list_recordings", "Sim-to-real calibration recordings.", {}, self.list_recordings)
        T("analyze_recording", "Analyze a recording: base response fit (delay, gain, accel, decel) and joint "
          "errors real vs sim.", {"id": {"type": "string"}}, self.analyze_recording, required=["id"])
        T("create_task_from_usd", "Create simulation tasks from a scene USD and robots (keys like g1d-dex1, "
          "r1a7d-dex2_5, h2d-dex1). name: task name part (required; letters, digits and -, starts with a letter) "
          "-> Isaac-<name>-<robot>-<end effector>-Joint. pose: {x, y, yaw} (deg) for all robots, or poses: {robot key: "
          "{x, y, yaw, joint_pos}} per robot (e.g. from suggest_robot_poses); omit both for automatic placement (best "
          "work surface spot). "
          "Lighting: dome_light intensity (omit: automatic, 0 if the scene has lights else 1000; 0: none), "
          "dome_color [r, g, b] 0..1, scene_lights intensity factor of the scene's own lights (default 1, 0: off), "
          "ambient_light renderer ambient light (unshadowed, lights closed rooms too; omit: default 1.0, 0: only the "
          "scene's lights / dome light), robot_metallic keep the metallic robot finish (default false). "
          "scene_check (default true): after generation the first task runs 1000 GPU steps headless and the scene "
          "physics is checked (job_status shows the lines): props that fell off their support or were knocked "
          "over while the scene settled, props that slide / tip over / turn NaN while the robot stands still, "
          "props that creep, and whether a reset brings them back. scene_repair (default true): when props do "
          "not rest, the check is repeated with other physics settings (a few minutes each, at most 4) and the "
          "best is written into the scene spec (SPEC physics_fixes); what is still wrong is listed. check: "
          "every task + rendered preview. Returns a job id.",
          {"usd": {"type": "string"}, "robots": {"type": "array", "items": {"type": "string"}},
           "name": {"type": "string"}, "pose": {"type": "object"}, "poses": {"type": "object"},
           "check": {"type": "boolean", "default": False},
           "scene_check": {"type": "boolean", "default": True},
           "scene_repair": {"type": "boolean", "default": True},
           "dome_light": {"type": "number", "minimum": 0},
           "dome_color": {"type": "array", "items": {"type": "number", "minimum": 0, "maximum": 1}, "minItems": 3, "maxItems": 3},
           "scene_lights": {"type": "number", "minimum": 0, "default": 1.0},
           "ambient_light": {"type": "number", "minimum": 0}, "robot_metallic": {"type": "boolean", "default": False}},
          self.create_task_from_usd, required=["usd", "robots", "name"])
        T("suggest_robot_poses", "Recommended robot standing poses in a scene USD (no simulator; ~seconds, cached): "
          "facing work surface edges (tables, counters) at the reference distance, collision-free base / body, "
          "lift joints set to the surface height; open floor spots if there is no work surface. Ranked by score "
          "(work height, usable surface depth, free space, graspable objects in reach). Coordinates in metres, z up, "
          "yaw in degrees. Pass a candidate's poses to create_task_from_usd(poses=...).",
          {"usd": {"type": "string"}, "robots": {"type": "array", "items": {"type": "string"}},
           "limit": {"type": "integer", "default": 8}},
          self.suggest_robot_poses, required=["usd", "robots"])
        T("job_status", "Status and log tail of a background job (task creation / check).",
          {"id": {"type": "string"}, "lines": {"type": "integer", "default": 40}}, self.job_status, required=["id"])

    def _tool(self, name, desc, props, fn, required=None):
        self.tools[name] = {"name": name, "description": desc, "fn": fn,
                            "inputSchema": {"type": "object", "properties": props, "required": required or []}}

    def list(self) -> list:
        return [{k: v for k, v in t.items() if k != "fn"} for t in self.tools.values()]

    def call(self, name: str, args: dict | None, source: str = "agent", request_id: str | None = None) -> dict:
        rid = request_id or uuid.uuid4().hex[:12]
        entry = {"time": time.time(), "tool": name, "args": dict(args or {}), "source": source, "request_id": rid}
        try:
            t = self.tools.get(name)
            if t is None:
                raise ApiError("NOT_FOUND", f"未知工具 {name}")
            args = args or {}
            schema = t["inputSchema"]
            unknown = [k for k in args if k not in schema["properties"]]
            missing = [k for k in schema["required"] if k not in args]
            if unknown or missing:
                raise ApiError("INVALID_ARGUMENT", (f"未知参数 {unknown} " if unknown else "") +
                               (f"缺少参数 {missing}" if missing else ""))
            res = t["fn"](**args)
            entry["ok"] = True
            entry["summary"] = (res.get("summary") if isinstance(res, dict) else None) or "ok"
            if isinstance(res, dict):
                res["request_id"] = rid
            return res
        except Exception as e:
            code, msg, _ = classify(e)
            entry.update(ok=False, code=code, summary=f"{code}: {msg}")
            raise ApiError(code, msg, getattr(e, "details", None)) from e
        finally:
            self.log.append(entry)

    # ------------------------------------------------------------------ implementations
    def list_tasks(self, robot=None, end_effector=None, query=None):
        out = []
        for t in catalog.catalog():
            if robot and t["robot"] != robot or end_effector and t["end_effector"] != end_effector:
                continue
            if query and query.lower() not in (t["id"] + t["scene_label"]).lower():
                continue
            out.append({k: t[k] for k in ("id", "robot", "end_effector", "scene", "scene_label", "mount", "wholebody")})
        return {"tasks": out, "summary": f"{len(out)} tasks"}

    def launch_sim(self, task, options=None):
        opts = {**load_settings()["launch"], **(options or {})}
        st = self.s.sim.start(task, opts, remember=False)  # agents do not change the UI's launch defaults
        return {"status": _brief(st), "summary": f"starting {task}"}

    def wait_sim_ready(self, timeout=300):
        t0 = time.time()
        while time.time() - t0 < float(timeout):
            st = self.s.sim.status()
            # running, and (if enabled) the simulation API listens (logged right after the controller started)
            if st["phase"] == "running" and (self.s.sim.api is None or self.s.sim.api_ready):
                return {"status": {**_brief(st), "sim_api": st.get("sim_api")}, "summary": "running"}
            if not st["running"]:
                return {"status": _brief(st), "log": self.s.sim.job.tail(30) if self.s.sim.job else [],
                        "summary": st["phase_label"]}
            time.sleep(1.0)
        return {"status": _brief(self.s.sim.status()), "summary": "timeout (still starting)"}

    def stop_sim(self):
        return {"status": _brief(self.s.sim.stop()), "summary": "stopping"}

    def sim_status(self, lines=20):
        st = self.s.sim.status()
        return {"status": _brief(st), "log": self.s.sim.job.tail(int(lines)) if self.s.sim.job else [],
                "summary": st["phase_label"]}

    def get_robot_state(self, target="sim"):
        link = self._ensure_link()
        time.sleep(0.25)
        side = self._side(target)
        robot = link.config["robot"]
        out = {"target": target, "robot": robot, "end_effector": link.config.get("end_effector"),
               "dds_domain": side.get("domain"), "task": side.get("task")}
        ls = side.get("lowstate")
        if ls:
            out["joints"] = {P.motor_label(robot, i): ls["q"][i] for i in P.get_robot(robot)["motors"] if i < len(ls["q"])}
        else:
            out["joints"] = None
            out["note"] = side.get("problem") or "no rt/lowstate received"
        if "base" in side:
            out["base"], out["base_cmd"] = side["base"], side.get("base_cmd")
        out["hands"] = side.get("hands")
        out["topics_hz"] = {k: v["hz"] for k, v in side["topics"].items() if v["hz"]}
        return {**out, "summary": f"{target}: {len(out['joints'] or {})} joints"}

    def get_camera_image(self, target="sim", camera="head", info=False):
        host = "127.0.0.1"
        if target == "real":
            host = load_settings()["real"].get("image_host")
            if not host:
                raise ApiError("INVALID_ARGUMENT", "未设置真机图像服务地址（真机校准页 → 图像服务 IP）")
        extra = {}
        before = None
        if info:
            if target != "sim":
                raise ApiError("UNSUPPORTED_CAPABILITY", "get_camera_image(info=true) 目前只接了仿真一侧的关节状态")
            before = self.get_camera_info(camera)["cameras"][camera]
        jpg = cammod.snapshot(host, camera)
        if info:
            after = self.get_camera_info(camera)["cameras"][camera]
            shift = max(float(np.linalg.norm(np.subtract(x["pose_base"]["pos"], y["pose_base"]["pos"])))
                        for x, y in zip(before["views"], after["views"]))
            extra = {"camera_info": after, "camera_moving": bool(shift > 0.002),
                     "frame_note": "views[].pose_base: optical frame (x right, y down, z forward) in the robot base "
                                   "frame, quat xyzw; pass a view and a pixel to locate_point"}
        blank = self._blank_image(jpg)
        if blank:
            extra["warning"] = blank
        return {"image_base64": base64.b64encode(jpg).decode(), "mime": "image/jpeg", **extra,
                "summary": f"{target} {camera} {len(jpg)} bytes"
                           + (" - the camera MOVED while the image was taken: take it again" if extra.get("camera_moving") else "")
                           + (f" - WARNING: {blank}" if blank else "")}

    @staticmethod
    def _blank_image(jpg: bytes) -> str | None:
        """Why an image carries no information (all black / one flat colour), or None. A simulator whose renderer did
        not start properly (GPU busy at start-up) serves black frames without any error (2026-11-27)."""
        try:
            import cv2

            g = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_4)
        except Exception:  # noqa: BLE001 - no OpenCV: no check
            return None
        if g is None:
            return "the image could not be decoded"
        if int(g.max()) < 8:
            return ("the image is completely black: the camera is not rendering (the simulator's renderer did not "
                    "start properly - often the GPU was busy while it started - or every light is off). Do not "
                    "measure in it: check the other cameras, then restart the simulation")
        if int(g.max()) - int(g.min()) < 6:
            return "the image is one flat colour: the camera is covered or looks at a blank surface"
        return None

    @staticmethod
    def _quat_matrix(q):
        x, y, z, w = (float(v) for v in q)
        n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
        x, y, z, w = x / n, y / n, z / n, w / n
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    def locate_point(self, observations, plane_z=None):
        if not isinstance(observations, list) or not observations:
            raise ApiError("INVALID_ARGUMENT", "locate_point: observations [{view, pixel}]")
        views = []
        for i, o in enumerate(observations):
            try:
                v = o["view"]
                pose = v.get("pose_base") or v["pose"]
                K = np.asarray(v["K"], float).reshape(3, 3)
                R, t = self._quat_matrix(pose["quat_xyzw"]), np.asarray(pose["pos"], float).reshape(3)
                uv = np.array([float(o["pixel"][0]) - float(v.get("x_offset", 0.0)), float(o["pixel"][1])])
                w, h = v.get("width"), v.get("height")
                lens = {"K": K, "distortion": v.get("distortion")}
            except (KeyError, TypeError, ValueError, IndexError):
                raise ApiError("INVALID_ARGUMENT", f"locate_point: observations[{i}]: {{view: one of get_camera_info's "
                                                   "views (K, pose_base, x_offset), pixel: [u, v] in the full image}")
            if w and h and not (-0.5 <= uv[0] <= float(w) and -0.5 <= uv[1] <= float(h)):
                raise ApiError("INVALID_ARGUMENT", f"locate_point: observations[{i}]: pixel {[round(float(x), 1) for x in o['pixel']]} is outside "
                                                   f"this view (it covers x {v.get('x_offset', 0)} .. "
                                                   f"{v.get('x_offset', 0) + w} of the image): wrong eye?")
            views.append((K, R, t, uv, lens))

        from launcher import camera_model as CM

        def ray(K, R, t, uv, lens):
            u = CM.undistort(lens, [uv])[0] if lens.get("distortion") else uv  # the lens first, then the pinhole
            d = R @ np.linalg.solve(K, np.array([u[0], u[1], 1.0]))
            return t, d / np.linalg.norm(d)

        def solve(pixels):
            rays = [ray(K, R, t, uv, lens) for (K, R, t, _, lens), uv in zip(views, pixels)]
            if len(rays) == 1:
                o, d = rays[0]
                if abs(d[2]) < 1e-6:
                    raise ApiError("INVALID_ARGUMENT", "locate_point: the viewing ray is parallel to the plane")
                s_ = (float(plane_z) - o[2]) / d[2]
                if s_ <= 0:
                    raise ApiError("INVALID_ARGUMENT", "locate_point: the plane is behind the camera for this pixel")
                return o + s_ * d, 0.0
            A, b_ = np.zeros((3, 3)), np.zeros(3)
            for o, d in rays:
                M = np.eye(3) - np.outer(d, d)
                A += M
                b_ += M @ o
            if np.linalg.eigvalsh(A)[0] < 1e-4 * len(rays):
                raise ApiError("INVALID_ARGUMENT", "locate_point: the viewing rays are (nearly) parallel - the views "
                                                   "are too close together for this distance: use a longer baseline")
            pt = np.linalg.solve(A, b_)
            gap = max(float(np.linalg.norm((np.eye(3) - np.outer(d, d)) @ (pt - o))) for o, d in rays)
            return pt, 2.0 * gap

        if len(views) == 1 and plane_z is None:
            raise ApiError("INVALID_ARGUMENT", "locate_point: one observation needs plane_z (or give a second view of "
                                               "the same point)")
        pixels = [v[3] for v in views]
        point, gap = solve(pixels)
        for k, (K, R, t, _, _) in enumerate(views):
            if float((R.T @ (point - t))[2]) <= 0:
                raise ApiError("INVALID_ARGUMENT", f"locate_point: the result is behind the camera of observation {k}: "
                                                   "these pixels do not show the same point")
        shift = 0.0
        for k in range(len(views)):
            for du, dv in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                moved = [pp + (np.array([du, dv], float) if j == k else 0.0) for j, pp in enumerate(pixels)]
                try:
                    shift = max(shift, float(np.linalg.norm(solve(moved)[0] - point)))
                except ApiError:
                    pass
        base = float(max(np.linalg.norm(views[i][2] - views[j][2]) for i in range(len(views)) for j in range(len(views))))
        dist = float(np.mean([np.linalg.norm(point - v[2]) for v in views]))
        out = {"point": [round(float(x), 4) for x in point], "frame": "base", "ray_gap_mm": round(1000 * gap, 1),
               "shift_per_pixel_mm": round(1000 * shift, 1), "distance_m": round(dist, 3),
               "method": "plane" if len(views) == 1 else f"{len(views)} rays", "baseline_m": round(base, 4)}
        notes = []
        if len(views) > 1 and gap > 0.004 + 0.004 * dist:
            notes.append(f"the rays miss each other by {1000 * gap:.0f} mm: the pixels are probably not the same point "
                         "(or the robot moved between the views)")
        if shift > 0.01:
            notes.append(f"one pixel of error moves the result {1000 * shift:.0f} mm: go closer or use a longer baseline "
                         "before grasping with it")
        if notes:
            out["note"] = "; ".join(notes)
        return {**out, "summary": f"point {out['point']} (base), ray gap {out['ray_gap_mm']} mm, "
                                  f"{out['shift_per_pixel_mm']} mm per pixel" + (f" - {notes[0]}" if notes else "")}

    # image name -> the scene cameras shown in it, left to right (the task configs' camera names, sim_main.py)
    CAMERA_VIEWS = {"head": (("left", "front_camera"), ("right", "front_right_camera")),
                    "left_wrist": (("mono", "left_wrist_camera"),), "right_wrist": (("mono", "right_wrist_camera"),)}

    def get_camera_info(self, camera="all"):
        if camera != "all" and camera not in self.CAMERA_VIEWS:
            raise ApiError("INVALID_ARGUMENT", f"camera: {', '.join(self.CAMERA_VIEWS)} | all")
        # the robot's own knowledge: calibration file + URDF kinematics of the DDS joint state (launcher/camera_model.py)
        r = self._reach_call("reach_cameras", timeout=60.0, target="sim")
        cams = r["cameras"]
        out = {k: v for k, v in cams.items() if camera in ("all", k)}
        if not out:
            raise ApiError("NOT_FOUND", f"机器人没有相机 {camera}（有: {', '.join(cams) or '无'}）")
        return {"cameras": out, "source": r.get("source"),
                "frame_note": "poses: optical frame (x right, y down, z forward) in the robot base frame (pose_base), "
                              "quat xyzw; valid for the robot's posture now. K is the pinhole part; `distortion` is "
                              "the lens (OpenCV model): a pixel must be undistorted before K gives its ray - "
                              "locate_point does that",
                "summary": ", ".join(f"{k} {v['image_size'][0]}x{v['image_size'][1]} ({len(v['views'])} view"
                                     f"{'s' if len(v['views']) > 1 else ''})" for k, v in out.items())}

    def reset_sim(self, kind="object", seed=None):
        released = ""
        if seed is not None or kind != "object":
            # the robot goes back to its default pose: a held move_ee goal would drive it to the old pose again
            try:
                if self.s.link.connected and self._reach_call("reach_release").get("released"):
                    released = "; the move_ee session was ended (the arms are not held any more)"
            except Exception:  # noqa: BLE001 - no session / no link: nothing to release
                pass
        if seed is not None:
            r = self.s.sim.sim_api().call("reset", seed=int(seed))
            return {**r, "summary": f"reset episode {r['episode']['id']} with seed {seed}{released}"}
        link = self._ensure_link()
        link.call("reset_sim", category="1" if kind == "object" else "2")
        return {"summary": f"reset {kind}{released}"}

    def _wait_activity(self, link, name: str, since: int, timeout: float) -> bool:
        """Until the worker's activity ``name`` ended (its "<name>_done" event after ``since``)."""
        return link.wait_event((f"{name}_done",), since, timeout) is not None

    def _settled_base(self, target: str, limit: float = 8.0) -> dict:
        """The base state once its pose stands still: the base coasts on after the last command and the published
        state lags (dead time, odometry rate) - longer in wall time when the simulator runs slower than real time."""
        t0, prev, same = time.time(), None, 0
        time.sleep(0.5)
        while True:
            b = dict(self._side(target).get("base") or {})
            keys = [k for k in ("x", "y", "yaw", "height") if k in b]
            still = prev is not None and all(abs(b[k] - prev.get(k, 1e9)) < 5e-4 for k in keys)
            same = same + 1 if still else 0
            if same >= 2 or time.time() - t0 > limit or not keys:
                return b
            prev = b
            time.sleep(0.45)  # more than one state snapshot (5 Hz)

    @staticmethod
    def _base_blocked(base: dict, moved: dict, linear: float, angular: float, duration: float) -> str | None:
        """A base that stands still but reports a velocity is pushed against something (the simulated base is
        velocity-controlled and stopped by obstacles; the contact keeps pushing it). Also: it moved much less than
        commanded. Pressed against an obstacle, the simulated upper body gets twisted (waist yaw) - back off."""
        lin, ang = abs(base.get("lin", 0.0)), abs(base.get("ang", 0.0))
        if lin > 0.10 or ang > 0.30:
            return (f"the base stands still but measures a velocity (lin {base.get('lin', 0.0):.2f} m/s, ang "
                    f"{base.get('ang', 0.0):.2f} rad/s): it is pressed against an obstacle (table leg, shelf, wall). "
                    "Back off a few centimetres - while it is pressed the upper body is disturbed (the waist yaw "
                    "twists) and move_ee may be refused")
        if abs(linear) > 0.05 and abs(angular) < 0.05 and duration >= 1.0 and "forward" in moved:
            expected = abs(linear) * (duration - 0.3)
            if abs(moved["forward"]) < 0.4 * expected:
                return (f"moved {moved['forward']:+.3f} m of about {math.copysign(expected, linear):+.2f} m commanded: "
                        "the base is blocked by an obstacle")
        return None

    def move_base(self, target="sim", linear=0.0, angular=0.0, lift=0.0, duration=1.0, force=False):
        link = self._ensure_link()
        robot = link.config["robot"]
        if not P.get_robot(robot)["mobile"]:
            raise ApiError("UNSUPPORTED_CAPABILITY", f"{P.get_robot(robot)['label']} 没有移动底盘")
        kw = {}
        duration = float(duration)
        if target == "real":
            a = load_settings()["agent"]
            if not a.get("allow_real_control"):
                raise PermissionError("用户未允许 Agent 控制真机（Agent 页 → 允许控制真机底盘）")
            linear = max(-a["real_max_linear"], min(a["real_max_linear"], float(linear)))
            angular = max(-a["real_max_angular"], min(a["real_max_angular"], float(angular)))
            duration = min(duration, float(a["real_max_duration"]))
            kw["confirm_real"] = True
        else:
            kw["robot_time"] = True  # the simulator's own time, as move_ee (it may run slower than real time)
        sent = max(0.05, min(10.0, duration))  # the worker's limit per command
        before = dict(self._need_state(target).get("base") or {})
        seq = link.last_seq()
        t0 = time.time()
        link.call("base", target=target, lin=float(linear), ang=float(angular), lift=float(lift),
                  duration=sent, force=bool(force), **kw)
        # the activity ends itself (robot time: at most duration / 0.05 wall seconds for a very slow simulator)
        done = self._wait_activity(link, "base", seq, (sent / 0.05 + 8.0) if target == "sim" else sent + 3.0)
        after = self._settled_base(target)
        moved = {}
        if all(k in before and k in after for k in ("x", "y", "yaw")):
            dx, dy = after["x"] - before["x"], after["y"] - before["y"]
            c, sn = np.cos(before["yaw"]), np.sin(before["yaw"])
            dyaw = (after["yaw"] - before["yaw"] + np.pi) % (2 * np.pi) - np.pi
            moved.update(forward=round(float(c * dx + sn * dy), 4), left=round(float(-sn * dx + c * dy), 4),
                         yaw=round(float(dyaw), 4))
        if "height" in before and "height" in after:
            moved["lift"] = round(after["height"] - before["height"], 4)
        out = {"base": after, "moved": moved, "duration": sent, "arms": self._arm_hold(),
               "time_base": "robot" if target == "sim" else "wall", "wall_s": round(time.time() - t0, 1),
               "summary": f"{target} base lin {linear} ang {angular} lift {lift} for {sent:g} s: moved {moved}"}
        blocked = self._base_blocked(after, moved, float(linear), float(angular), sent) if target == "sim" else None
        if blocked:
            out["blocked"] = blocked
            out["summary"] += " - BLOCKED: " + blocked.split(":")[0]
        if sent < duration:
            out["note"] = f"duration capped at {sent:g} s per call (asked {duration:g}): call again to go on"
        if not done:
            out["note"] = (out.get("note", "") + " the command stream did not report its end in time").strip()
        return out

    BASE_RAMP_S = 0.22  # time the base loses to its acceleration ramps (0.6 s at 0.2 m/s moved 0.077 m, 2026-11-27)

    @staticmethod
    def _clearance_inputs(obstacles, footprint, margin, robot=None):
        """Points, footprint (given, or the robot's own from its URDF) and margin. robot: the key of the robot."""
        try:
            pts = bc.parse_obstacles(obstacles)
            if footprint is None:
                if robot not in be.URDFS:
                    raise ValueError(f"footprint: no URDF for {robot or 'this robot'} - give footprint "
                                     "{front, back, left, right} [m]")
                fp = dict(be.default_footprint(robot))
            else:
                fp = bc.parse_footprint(footprint)
        except ValueError as e:
            raise ApiError("INVALID_ARGUMENT", str(e)) from e
        m = float(margin)
        if not math.isfinite(m) or not 0.0 <= m <= 1.0:
            raise ApiError("INVALID_ARGUMENT", "margin [m] within 0 .. 1")
        return pts, fp, m

    def check_base_clearance(self, obstacles, footprint=None, margin=0.10, robot=None):
        pts, fp, m = self._clearance_inputs(obstacles, footprint, margin, robot)
        c = bc.check(pts, fp, m)
        out = {"nearest_gap": bc.json_number(c["nearest_gap"]), "forward_free": bc.json_number(c["forward_free"]),
               "backward_free": bc.json_number(c["backward_free"]), "turn_gap": bc.json_number(c["turn_gap"]),
               "turn_clear": bool(c["turn_gap"] >= m), "margin": m, "points": c["points"], "nothing_moved": True,
               "footprint": fp, "footprint_source": "given" if footprint is not None else f"URDF of {robot}"}
        fmt = lambda v: "none" if v is None else f"{v:.3f} m"  # noqa: E731
        out["summary"] = (f"{c['points']} points: nearest surface {fmt(out['nearest_gap'])} from the outline; forward "
                          f"free {fmt(out['forward_free'])}, backward free {fmt(out['backward_free'])}; turn "
                          f"{'clear' if out['turn_clear'] else 'BLOCKED'} (gap {fmt(out['turn_gap'])}, margin {m} m)")
        return out

    def drive_base(self, forward=0.0, turn=None, yaw=None, tolerance=0.015, yaw_tolerance=0.02,
                   obstacles=None, footprint=None, margin=0.10):
        link = self._ensure_link()
        if not P.get_robot(link.config["robot"])["mobile"]:
            raise ApiError("UNSUPPORTED_CAPABILITY", f"{P.get_robot(link.config['robot'])['label']} 没有移动底盘")
        if turn is not None and yaw is not None:
            raise ApiError("INVALID_ARGUMENT", "drive_base: turn (relative) or yaw (absolute), not both")
        forward = float(forward or 0.0)
        if not math.isfinite(forward) or abs(forward) > 10.0:
            raise ApiError("INVALID_ARGUMENT", "drive_base: forward within +-10 m per call")
        tolerance, yaw_tolerance = max(0.005, float(tolerance)), max(0.005, float(yaw_tolerance))
        guard = obstacles is not None
        if not guard and footprint is not None:
            raise ApiError("INVALID_ARGUMENT", "drive_base: footprint needs obstacles (see check_base_clearance)")
        if guard:
            pts, fp, m = self._clearance_inputs(obstacles, footprint, margin, link.config["robot"])
        wrap = lambda x: (x + math.pi) % (2 * math.pi) - math.pi  # noqa: E731
        start = dict(self._need_state("sim").get("base") or {})
        if not all(k in start for k in ("x", "y", "yaw")):
            raise ApiError("INVALID_SIM_STATE", "drive_base: no base odometry from the simulator")
        base, blocked, calls, last = start, None, 0, {}
        goal_yaw = float(yaw) if yaw is not None else (start["yaw"] + float(turn) if turn is not None else None)
        near = None
        if guard:
            near = bc.check(pts, fp, m)  # obstacles are in the base frame now = the start pose
            if (goal_yaw is not None and abs(wrap(goal_yaw - start["yaw"])) > yaw_tolerance
                    and near["turn_gap"] < m):
                blocked = (f"turn would sweep an obstacle: the nearest surface is {near['turn_gap']:.3f} m outside "
                           f"the turning circle (margin {m} m). Nothing was turned - move the other way or re-measure")
        if goal_yaw is not None and not blocked:
            for _ in range(8):
                err = wrap(goal_yaw - base["yaw"])
                if abs(err) < yaw_tolerance:
                    break
                w = 0.8 if abs(err) > 0.5 else 0.3
                last = self.move_base(angular=math.copysign(w, err),
                                      duration=round(min(10.0, abs(err) / w + (0.25 if w > 0.5 else 0.1)), 2))
                calls += 1
                base, blocked = last["base"], last.get("blocked")
                if blocked:
                    break
        heading, origin = base["yaw"], (base["x"], base["y"])
        clipped = None
        fwd = forward
        if guard and fwd and not blocked:
            # the obstacles seen from the pose the base has now (after a turn it is another frame)
            here = bc.check(bc.to_frame(pts, (start["x"], start["y"], start["yaw"]),
                                        (base["x"], base["y"], base["yaw"])), fp, m)
            free = here["forward_free"] if fwd > 0 else here["backward_free"]
            if abs(fwd) > free:
                fwd = math.copysign(max(0.0, free), fwd)
                clipped = {"requested": forward, "allowed": round(fwd, 4),
                           "reason": f"an obstacle reaches the outline + {m} m margin after {free:.3f} m"}
        travelled = 0.0
        if fwd and not blocked:
            c, sn = math.cos(heading), math.sin(heading)
            for _ in range(10):
                travelled = c * (base["x"] - origin[0]) + sn * (base["y"] - origin[1])
                err = fwd - travelled
                if abs(err) < tolerance:
                    break
                v = 0.4 if abs(err) > 0.5 else 0.2 if abs(err) > 0.08 else 0.1
                last = self.move_base(linear=math.copysign(v, err),
                                      duration=round(min(10.0, abs(err) / v + self.BASE_RAMP_S * (1.0 if v > 0.1 else 0.5)), 2))
                calls += 1
                base, blocked = last["base"], last.get("blocked")
                travelled = c * (base["x"] - origin[0]) + sn * (base["y"] - origin[1])
                if blocked:
                    break
        dx, dy = base["x"] - start["x"], base["y"] - start["y"]
        c0, s0 = math.cos(start["yaw"]), math.sin(start["yaw"])
        moved = {"forward": round(c0 * dx + s0 * dy, 4), "left": round(-s0 * dx + c0 * dy, 4),
                 "yaw": round(wrap(base["yaw"] - start["yaw"]), 4)}
        error = {}
        if goal_yaw is not None:
            error["yaw"] = round(wrap(goal_yaw - base["yaw"]), 4)
        if forward:
            error["forward"] = round(forward - travelled, 4)  # what is left of the request (not of the cut)
        ok = (not blocked and not clipped and abs(error.get("yaw", 0.0)) < 2 * yaw_tolerance
              and abs(error.get("forward", 0.0)) < 2 * tolerance)
        out = {"base": base, "moved": moved, "error": error, "reached": bool(ok), "move_base_calls": calls,
               "arms": last.get("arms") or self._arm_hold(),
               "summary": f"base at x {base['x']:.3f} y {base['y']:.3f} yaw {base['yaw']:.3f} (odometry); moved {moved}"
                          + ("" if ok else f"; NOT reached, left {error}")}
        if guard:
            out["guard"] = {"margin": m, "nearest_gap": bc.json_number(near["nearest_gap"]), "footprint": fp,
                            "footprint_source": "given" if footprint is not None else f"URDF of {link.config['robot']}"}
        if clipped:
            out["clipped"] = clipped
            out["summary"] += f"; CUT to {clipped['allowed']} m of {clipped['requested']} m: {clipped['reason']}"
        if blocked:
            out["blocked"] = blocked
            out["summary"] += " - BLOCKED: " + blocked.split(":")[0]
        return out

    def set_joint_positions(self, positions, duration=1.5, force=False):
        link = self._ensure_link()
        robot = link.config["robot"]
        q = {str(self._motor_index(robot, k)): float(v) for k, v in positions.items()}
        seq = link.last_seq()
        r = link.call("set_joints", target="sim", q=q, duration=float(duration), force=bool(force)).get("data") or {}
        if r.get("via") == "move_ee session":  # ramped by the session in robot time: wait for it
            t0 = time.time()
            while time.time() - t0 < float(duration) / 0.05 + 5.0:
                time.sleep(0.2)
                if not (link.call("gripper_state").get("data") or {}).get("busy"):
                    break
            return {"via": "move_ee session (the arms keep their goals)", "summary": f"moved {len(q)} joints"}
        self._wait_activity(link, "joints", seq, float(duration) + 3.0)
        return {"via": "rt/lowcmd", "arms": self._arm_hold(), "summary": f"moved {len(q)} joints"}

    def set_gripper(self, right=None, left=None, duration=1.0, wait=True):
        link = self._ensure_link()
        self._need_state("sim")
        robot, ee = link.config["robot"], link.config.get("end_effector")
        if ee != "dex1":
            raise ApiError("UNSUPPORTED_CAPABILITY", f"set_gripper 只支持 Dex1 夹爪（当前末端: {ee or '-'}）")
        full = P.dex1_full_width(robot)
        cmd = {}
        for side, v in (("right", right), ("left", left)):
            if v is None:
                continue
            if isinstance(v, str):
                if v not in ("open", "close"):
                    raise ApiError("INVALID_ARGUMENT", f"{side}: 开口宽度 [m]，或 \"open\" / \"close\"")
                w = full if v == "open" else 0.0
            else:
                w = float(v)
                if not np.isfinite(w) or w < 0:
                    raise ApiError("INVALID_ARGUMENT", f"{side}: 开口宽度 [m] 必须 >= 0")
            cmd[side] = min(w, full)
        if not cmd:
            raise ApiError("INVALID_ARGUMENT", "set_gripper: 给出 right 和 / 或 left（开口宽度 [m]，或 \"open\" / \"close\"）")
        to_q = lambda w: w / full * P.DEX1_MOTOR_OPEN  # noqa: E731
        to_w = lambda q: None if q is None else round(float(q) / P.DEX1_MOTOR_OPEN * full, 4)  # noqa: E731
        r = link.call("gripper", target="sim", q={k: to_q(w) for k, w in cmd.items()}, duration=float(duration)).get("data") or {}
        state = lambda: (link.call("gripper_state").get("data") or {})  # noqa: E731
        st = state()
        if wait:
            # until the command is out and the fingers stand still (robot time: the simulator may be slow)
            t0, prev, still = time.time(), None, 0
            limit = float(duration) / 0.05 + 10.0
            while time.time() - t0 < limit:
                time.sleep(0.25)
                st = state()
                q = [st["q"].get(k) for k in cmd]
                still = still + 1 if (not st.get("busy") and prev is not None and all(
                    a is not None and b is not None and abs(a - b) < 0.01 for a, b in zip(q, prev))) else 0
                prev = q
                if still >= 3:
                    break
        out = {}
        for k, w in cmd.items():
            m = to_w(st["q"].get(k))
            out[k] = {"commanded_m": round(w, 4), "measured_m": m,
                      "holding": bool(m is not None and m - w > 0.003)}
        held = [k for k, v in out.items() if v["holding"]]
        return {"grippers": out, "full_width_m": full, "via": r.get("via"), "arms": self._arm_hold(),
                "summary": ", ".join(f"{k} {v['measured_m']} m (commanded {v['commanded_m']})" for k, v in out.items())
                           + (f"; holding something: {', '.join(held)}" if held else "")}

    def emergency_stop(self):
        if self.s.link.connected:
            self.s.link.call("estop", timeout=5.0)
        return {"summary": "stopped"}

    def list_recordings(self):
        recs = list_recordings()
        return {"recordings": [{k: r.get(k) for k in ("id", "label", "robot", "mode", "duration", "has_real",
                                                      "has_sim", "has_analysis")} for r in recs],
                "summary": f"{len(recs)} recordings"}

    def analyze_recording(self, id):
        r = calib.analyze(id)
        base = r.get("base") or {}
        brief = {ax: {k: a.get(k) for k in ("fitted", "current", "error_current", "error_fitted", "improvement",
                                            "sim_vs_real", "note")}
                 for ax, a in (base.get("axes") or {}).items()}
        joints = [{k: j.get(k) for k in ("name", "bias", "rms", "max", "lag_ms", "track_real", "track_sim")}
                  for j in (r.get("joints") or {}).get("joints", [])]
        return {"base": brief, "base_notes": base.get("notes"), "joints": joints,
                "joint_notes": (r.get("joints") or {}).get("notes"), "summary": f"analyzed {id}"}

    def suggest_robot_poses(self, usd, robots, limit=8):
        r = task_builder.topview_wait(self.s.jobs, {"usd": usd})
        meta = r["meta"]
        kinds = {}
        for k in robots:
            if k not in meta["profiles"]:
                raise ValueError(f"未知机器人 {k}（可选: {', '.join(meta['profiles'])}）")
            kinds[k] = meta["profiles"][k]["kind"]
        out = []
        for c in meta["candidates"]:
            ps = {k: c["poses"][kd] for k, kd in kinds.items()}
            if not all(p["ok"] for p in ps.values()):
                continue
            out.append({"id": c["id"], "type": c["type"], "surface_z": c["surface_z"], "anchor": c["anchor"],
                        "objects_in_reach": c["objects"], "score": min(p["score"] for p in ps.values()),
                        "poses": {k: {key: p[key] for key in ("x", "y", "yaw", "joint_pos")} for k, p in ps.items()}})
        out.sort(key=lambda c: -c["score"])
        out = out[:max(1, int(limit))]
        return {"candidates": out, "marker": meta.get("marker"), "image": r["url"] + "top.png",
                "warnings": meta.get("warnings") or [],
                "summary": f"{len(out)} poses" + (f", best score {out[0]['score']}" if out else "")}

    def create_task_from_usd(self, usd, robots, name, pose=None, check=False, dome_light=None, dome_color=None,
                             scene_lights=None, ambient_light=None, robot_metallic=False, poses=None, scene_check=True,
                             scene_repair=True):
        params = {"usd": usd, "robots": robots, "name": name, "check": bool(check), "scene_check": bool(scene_check),
                  "scene_repair": bool(scene_repair),
                  "dome_light": dome_light,
                  "dome_color": dome_color, "scene_lights": scene_lights, "ambient_light": ambient_light,
                  "robot_metallic": bool(robot_metallic),
                  "pose_mode": "manual" if (pose or poses) else "auto", "pose": pose, "poses": poses}
        job = task_builder.start(self.s.jobs, params, "generate")
        return {"job": job.id, "summary": f"job {job.id}"}

    # ------------------------------------------------------------------ arm goals (launcher/reach_exec.py in the DDS worker)
    def _root_pose(self):
        """Robot root pose in the simulator's env frame (position, rotation matrix) from the simulation API."""
        r = self.s.sim.sim_api().call("get_state", fields=["robot"])["robot"]["root_pose"]
        return np.asarray(r["pos"], float), _quat_to_mat(r["quat_xyzw"])

    def _to_base(self, pose, root):
        if pose is None or pose == "hold":
            return pose
        p, R = root
        pos = R.T @ (np.asarray(pose["pos"], float) - p)
        quat = _mat_to_quat(R.T @ _quat_to_mat(pose["quat_xyzw"]))
        return {"pos": pos.tolist(), "quat_xyzw": quat.tolist()}

    def _from_base(self, pose, root):
        p, R = root
        pos = R @ np.asarray(pose["pos"], float) + p
        return {"pos": [round(float(x), 5) for x in pos],
                "quat_xyzw": [round(float(x), 6) for x in _mat_to_quat(R @ _quat_to_mat(pose["quat_xyzw"]))]}

    def _reach_call(self, cmd, timeout=10.0, **kw):
        return self._ensure_link().call(cmd, timeout=timeout, **kw).get("data") or {}

    def _wait_goal(self, gid, wait: float) -> dict:
        t0 = time.time()
        while True:
            g = self._reach_call("reach_get", goal_id=gid)
            if g["status"] not in ("accepted", "executing") or time.time() - t0 >= wait:
                return g
            time.sleep(0.2)

    @staticmethod
    def _compact_goal(g: dict) -> dict:
        """The result repeats the last feedback: keep it once."""
        res = g.get("result")
        if isinstance(res, dict) and res.get("feedback") == g.get("feedback"):
            g = {**g, "result": {k: v for k, v in res.items() if k != "feedback"}}
        return g

    def move_ee(self, right=None, left=None, frame="base", obstacles=None, timeout=10.0, tolerance_mm=5.0,
                tolerance_deg=2.0, settle=0.3, wait=False, wait_timeout=60.0, target="sim", max_follow_error=None,
                trace=False, tcp_offset=None, stall_timeout=None):
        if target == "real":
            raise ApiError("UNSUPPORTED_CAPABILITY", "move_ee 目前只支持仿真（真机执行器尚未放开）")
        root = None
        if frame == "env":
            root = self._root_pose()
            right, left = self._to_base(right, root), self._to_base(left, root)
        rows = []
        for i, b in enumerate(obstacles or []):
            try:
                c = {"pos": b["center"], "quat_xyzw": b.get("quat_xyzw", [0, 0, 0, 1])}
                c = self._to_base(c, root) if root is not None else c
                rows.append(list(c["pos"]) + list(c["quat_xyzw"]) + [float(x) for x in b["size"]] + [1.0])
            except (KeyError, TypeError, ValueError):
                raise ApiError("INVALID_ARGUMENT", f"obstacles[{i}]: {{center: [x,y,z], quat_xyzw: [4], size: [3]}}")
        g = self._reach_call("reach_goal", timeout=60.0, target=target, right=right, left=left, obstacles=rows or None,
                             goal_timeout=float(timeout), tolerance_mm=tolerance_mm, tolerance_deg=tolerance_deg,
                             settle=settle, **({"max_follow_error": float(max_follow_error)} if max_follow_error else {}),
                             **({"trace": True} if trace else {}),
                             **({"tcp_offset": tcp_offset} if tcp_offset is not None else {}),
                             **({"stall_timeout": float(stall_timeout)} if stall_timeout is not None else {}))
        if wait:
            g = self._wait_goal(g["id"], float(wait_timeout))
        msg = (g.get("result") or {}).get("message")
        out = {**self._compact_goal(g), "frame_note": "goal poses shown in the base frame",
               "summary": f"{g['id']} {g['status']}" + (f": {msg}" if msg and g["status"] != "succeeded" else "")}
        if g.get("status") == "aborted" and ((g.get("feedback") or {}).get("stalled") or {}).get("cause") == "contact":
            # a grasp point is often reached with the pads already around the object: the stall is then the object
            # (or the basket wall it stands in), not a failed approach
            out["hint"] = ("pushing against something: if this was the grasp point, close the gripper now "
                           "(set_gripper close) - `holding` with the measured width means the object is between the "
                           "pads. Otherwise back off along the way you came before anything else.")
        return out

    def lower_until_contact(self, arm, pos, quat_xyzw, z_min, step=0.01, stall_timeout=1.5, settle=0.3):
        """Lower one TCP straight down in small steps from pos[2] until something stops it (move_ee stalls with the
        cause `contact`). The other arm holds. The hand must already be at pos (move there first). Returns where it
        touched and the last height it reached freely."""
        if arm not in ("right", "left"):
            raise ApiError("INVALID_ARGUMENT", "lower_until_contact: arm is right or left")
        x, y, z = (float(v) for v in pos)
        z_min = float(z_min)
        step = max(0.002, min(0.05, float(step)))
        quat = [float(v) for v in quat_xyzw]
        last = z
        while z > z_min + 1e-6:
            z = max(z_min, z - step)
            g = self.move_ee(**{arm: {"pos": [x, y, z], "quat_xyzw": quat}}, wait=True, settle=settle,
                             stall_timeout=stall_timeout)
            if g.get("status") == "succeeded":
                last = z
                continue
            cause = ((g.get("feedback") or {}).get("stalled") or {}).get("cause")
            if cause == "contact":
                return {"contact": True, "contact_z": round(z, 4), "last_free_z": round(last, 4),
                        "summary": f"{arm} touched something at z {z:.3f} m (last free z {last:.3f} m); "
                                   "the hand holds there. Close / open the gripper, then retreat along the way it came."}
            return {"contact": False, "stopped": cause or g.get("status"), "at_z": round(z, 4),
                    "summary": f"{arm} stopped at z {z:.3f} m: {cause or g.get('status')} (not a contact). "
                               f"{g.get('summary', '')}"}
        return {"contact": False, "stopped": "reached z_min", "at_z": round(z_min, 4),
                "summary": f"{arm} reached z_min {z_min:.3f} m without touching anything"}

    def get_goal(self, goal_id=None, wait=0):
        g = self._wait_goal(goal_id, float(wait)) if wait else self._reach_call("reach_get", goal_id=goal_id)
        fb = g.get("feedback") or {}
        err = ", ".join(f"{k} {v} mm" for k, v in (fb.get("pos_err_mm") or {}).items())
        return {**self._compact_goal(g), "summary": f"{g['id']} {g['status']}" + (f" ({err})" if err else "")}

    def cancel_goal(self, goal_id=None):
        g = self._reach_call("reach_cancel", goal_id=goal_id)
        return {**g, "summary": f"{g['id']} {g['status']}"}

    def release_arms(self):
        r = self._reach_call("reach_release")
        return {**r, "summary": "released" if r.get("released") else "no move_ee session"}

    def check_reach(self, poses, frame="base", tcp_offset=None, target="sim", body=None):
        if target == "real":
            raise ApiError("UNSUPPORTED_CAPABILITY", "check_reach 目前只支持仿真")
        if not isinstance(poses, list) or not poses:
            raise ApiError("INVALID_ARGUMENT", "check_reach: poses [{arm, pos, quat_xyzw}]")
        root = self._root_pose() if frame == "env" else None
        rows = []
        for i, pz in enumerate(poses):
            try:
                c = {"pos": pz["pos"], "quat_xyzw": pz["quat_xyzw"]}
                c = self._to_base(c, root) if root is not None else c
                rows.append({"arm": pz.get("arm", "right"), "pos": list(c["pos"]), "quat_xyzw": list(c["quat_xyzw"])})
            except (KeyError, TypeError, ValueError):
                raise ApiError("INVALID_ARGUMENT", f"check_reach: poses[{i}]: {{arm: right | left, pos [3], quat_xyzw [4]}}")
        r = self._reach_call("reach_check", timeout=120.0, target=target, poses=rows,
                             **({"tcp_offset": tcp_offset} if tcp_offset is not None else {}),
                             **({"body": body} if body else {}))
        n = {v: sum(1 for x in r["poses"] if x["verdict"] == v) for v in ("ok", "edge", "unreachable")}
        return {**r, "frame_note": "poses shown in the base frame",
                "summary": f"{len(r['poses'])} poses: {n['ok']} ok, {n['edge']} edge, {n['unreachable']} unreachable "
                           f"({'IF the body stood at' if r['body'].get('hypothetical') else 'at'} lift {r['body']['lift']} m, "
                           f"waist pitch {r['body']['waist_pitch']} rad)"}

    def get_ee_pose(self, frame="base", target="sim"):
        if target == "real":
            raise ApiError("UNSUPPORTED_CAPABILITY", "get_ee_pose 目前只支持仿真")
        r = self._reach_call("reach_pose", timeout=60.0, target=target)
        if frame == "env":
            root = self._root_pose()
            r = {**r, "frame": "env", "right": self._from_base(r["right"], root), "left": self._from_base(r["left"], root)}
        r["arms"] = self._arm_hold()
        return {**r, "summary": f"TCP right {r['right']['pos']}, left {r['left']['pos']} ({r['frame']})"}

    # ------------------------------------------------------------------ simulation API
    def sim_get_manifest(self):
        m = self.s.sim.sim_api().call("manifest")
        return {**m, "summary": f"{len(m['joints'])} joints, action dim {sum(a['dim'] for a in m['actions'])}"}

    def sim_get_state(self, fields=None):
        r = self.s.sim.sim_api().call("get_state", fields=fields)
        return {**r, "summary": f"tick {r['status']['tick']}"}

    def sim_control(self, action):
        api = self.s.sim.sim_api()
        r = {"pause": lambda: api.call("pause"), "resume": lambda: api.call("resume"),
             "stepped": lambda: api.call("set_mode", mode="stepped"),
             "realtime": lambda: api.call("set_mode", mode="realtime"),
             "status": lambda: api.call("get_status")}.get(action)
        if r is None:
            raise ApiError("INVALID_ARGUMENT", "action: pause | resume | stepped | realtime | status")
        st = r()
        return {**st, "summary": f"mode {st['mode']}{' (paused)' if st['paused'] else ''}"}

    def sim_step(self, n=1, targets=None, until_done=False):
        n = int(n)
        r = self.s.sim.sim_api().call("step", timeout=max(30.0, n * 0.2), n=n, targets=targets,
                                      until_done=bool(until_done))
        return {**r, "summary": f"{r['steps']} steps, reward {r['reward_sum']}"}

    def sim_set_joint_targets(self, targets=None, clear=False):
        api = self.s.sim.sim_api()
        r = api.call("clear_joint_targets") if clear or not targets else api.call("set_joint_targets", targets=targets)
        return {**r, "summary": f"{len(r['overridden'])} joint targets"}

    def experiment_get_episode(self):
        r = self.s.sim.sim_api().call("get_episode")
        return {**r, "summary": f"episode {r['id']} seed {r['seed']} steps {r['steps']}"}

    def _api_or_none(self):
        st = self.s.sim.status()
        return self.s.sim.api if st.get("sim_api") else None

    def _sim_json(self) -> dict:
        r = self._ensure_link().call("sim_json")
        out = {}
        for topic, v in (r.get("data") or {}).items():
            try:
                out[topic] = json.loads(v["data"])
            except ValueError:
                continue
        return out

    def scene_get_objects(self, query=None, radius=None, limit=40):
        api = self._api_or_none()
        if api is not None:
            st = api.call("get_state", fields=["objects", "scene_objects", "robot"])
            objs = st["objects"]
            out = {"objects": objs, "frame": "env (task origin)", "source": "sim_api"}
            props = st.get("scene_objects")
            n_props = 0
            if props and props.get("names"):
                root_p = np.asarray(st["robot"]["root_pose"]["pos"], float)
                root_R = _quat_to_mat(st["robot"]["root_pose"]["quat_xyzw"])
                pos = np.asarray(props["pos"], float).reshape(-1, 3)
                dist = np.linalg.norm(pos - root_p, axis=1)
                keep = np.ones(len(pos), bool)
                if query:
                    keep &= np.array([str(query).lower() in n.lower() for n in props["names"]])
                if radius is not None:
                    keep &= dist <= float(radius)
                order = [i for i in np.argsort(dist) if keep[i]]
                n_props = len(order)
                rows = []
                for i in order[:max(1, int(limit))]:
                    rows.append({"name": props["names"][i], "pos": [round(float(x), 4) for x in pos[i]],
                                 "pos_base": [round(float(x), 4) for x in root_R.T @ (pos[i] - root_p)],
                                 "quat_xyzw": props["quat_xyzw"][i], "distance": round(float(dist[i]), 3)})
                out["scene_props"] = rows
                out["scene_props_total"] = len(props["names"])
                out["scene_props_matching"] = n_props
            elif not objs:
                out["note"] = ("this task registers no task objects and the scene has no movable props the simulator "
                               "can list: locate things from the cameras (get_camera_image, get_camera_info)")
            return {**out, "summary": f"{len(objs)} task objects" + (
                f", {min(n_props, max(1, int(limit)))} of {n_props} matching scene props "
                f"({len(props['names'])} in the scene)" if props and props.get("names") else "")}
        st = self._sim_json().get("rt/sim_state")
        if not st:
            raise ApiError("INVALID_SIM_STATE", "没有收到仿真的 rt/sim_state（仿真是否在运行？）")
        init = st.get("init_state")
        init = json.loads(init) if isinstance(init, str) else (init or {})
        objs = {}
        for kind in ("rigid_object", "articulation"):
            for name, s in (init.get(kind) or {}).items():
                if name == "robot" or "root_pose" not in s:
                    continue
                pose = s["root_pose"][0]
                o = {"type": kind, "pos": [round(v, 4) for v in pose[:3]], "quat_xyzw": [round(v, 5) for v in pose[3:7]]}
                if s.get("joint_position"):
                    o["joint_pos"] = [round(v, 4) for v in s["joint_position"][0]]
                objs[name] = o
        return {"objects": objs, "frame": "world", "source": "dds rt/sim_state", "task": st.get("task_name"),
                "summary": f"{len(objs)} objects"}

    def task_get_reward(self):
        api = self._api_or_none()
        if api is not None:
            r = api.call("get_state", fields=["rewards", "terminations"])
            return {"rewards": r["rewards"], "terminations": r["terminations"], "success": r.get("success"),
                    "source": "sim_api", "summary": f"reward {r['rewards']['total']}"}
        rw = self._sim_json().get("rt/rewards_state")
        if rw is None:
            raise ApiError("UNSUPPORTED_CAPABILITY", "仿真没有发布 rt/rewards_state；用 --sim_api 启动可读取奖励与终止状态")
        return {"rewards": rw, "source": "dds rt/rewards_state", "summary": "reward (dds)"}

    def job_status(self, id, lines=40):
        job = self.s.jobs.get(id)
        if job is None:
            raise KeyError(f"未知任务 {id}")
        return {**job.info(), "log": job.tail(int(lines)), "summary": "running" if job.running else
                f"done ({job.returncode})"}


def _quat_to_mat(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    n = (x * x + y * y + z * z + w * w) ** 0.5 or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _mat_to_quat(R) -> np.ndarray:
    """xyzw, w >= 0."""
    R = np.asarray(R, float)
    w = np.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    x = np.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0
    y = np.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0
    z = np.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0
    x = np.copysign(x, R[2, 1] - R[1, 2])
    y = np.copysign(y, R[0, 2] - R[2, 0])
    z = np.copysign(z, R[1, 0] - R[0, 1])
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def _brief(st: dict) -> dict:
    return {k: st.get(k) for k in ("running", "task", "robot", "end_effector", "phase", "phase_label", "progress",
                                   "errors", "command")}
