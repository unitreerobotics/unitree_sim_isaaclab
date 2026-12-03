# Real-robot Calibration

English | [中文](real_robot_calibration_zh.md) · [Back to README](../../README.md#sim-launcher)

The "Real-robot calibration" page makes the arms of the real robot run a standard motion sequence and records it, then uses the recording to identify the properties of each arm joint relative to the URDF model (latency, armature, friction, bias, gravity scale) and writes them to the simulation parameters `robots/sysid/<robot>.py`, so that the simulated arms respond like the real ones. Afterwards the same recording can be "replayed in sim" to compare the tracking gap between sim and real robot before and after writing.

Currently supported: **G1-D, R1-A7-D, H2-D**. The launcher connects to the simulation (DDS domain 1) and the real robot (DDS domain 0) at the same time; they do not interfere.

> ⚠ **This page makes the real robot's arms move by themselves.** Before starting, make sure there are no people or obstacles within the safety radius (about 1.3–1.5 m) around the robot, and that the remote / e-stop is at hand with someone dedicated to watching. An "E-stop" button is always at the bottom right of the page.

![Real-robot calibration page](../../img/launcher/real_robot_calibration_en.png)

## Overview

1. Connect the real robot → 2. Preview the motion, choose amplitude and joints → 3. Complete the safety check item by item → 4. Start the arm excitation (recorded automatically) → 5. Automatic analysis, confirm writing the sim parameters → 6. Verify by replaying in sim

## 1. Connect

At the top of the page choose the **Robot**, **End effector** and **Real-robot NIC** (the network interface connected to the robot), then click "Connect". The status line below shows:

- "● Real-robot data OK", or "● No rt/lowstate from the real robot" (check that the NIC is right and the robot is powered on);
- the lift height;
- "⚠ Another program is publishing rt/lowcmd": unirobot, teleoperation, keyboard tools etc. are controlling the robot and must be closed before the excitation.

The end effector must match what is actually mounted on the robot: it is not excited, but as a load it is part of the planning, gravity feed-forward, self-collision check and fit (using the same URDF as the simulation, e.g. `g1_d_dex3_1.urdf` for G1-D Dex3, `r1_d_with_dex2_5.urdf` for R1-A7-D Dex2_5). With the wrong choice the mass difference of the hand (about 0.1–0.2 kg, about 0.5 N·m at the shoulder) would be written into the simulation as a joint bias.

## 2. Preview the motion

After a robot is selected, the left side shows the **motion animation**: the real model of the robot (URDF, rendered with three.js); the animation is the actual motion that will be executed.

- Mouse: left-drag to rotate, right-drag to pan, wheel to zoom; views Front-diagonal / Front / Top (safety circle) / Rear-diagonal;
- Timeline: play / drag, speed 1× / 4× / 10×; the current motion segment is shown below;
- The joint being excited is highlighted; the red circle on the floor is the safety radius to keep clear;
- Start pose: the measured pose once connected to the real robot, otherwise the typical arms-hanging pose.

Settings on the right:

| Setting | Description |
|---|---|
| Amplitude | 25% / 50% / 75% / 100%. Use a small amplitude the first time |
| Joints (both arms together) | Joints to excite; hovering shows the joint's range of motion. For G1-D and R1-A7-D the **waist yaw** is optional and unticked by default |
| Dry run (send no commands) | Runs all checks, timing and recording, but sends no commands to the real robot |

The header line shows the total duration, max speed, lift height and safety radius. All 7 joints at 50% amplitude take about 7 minutes.

### The motion

Both arms mirrored at the same time, joint by joint: from the start pose (arms hanging) move slowly to the working pose in front of the body, then for each joint in turn

1. **Staircase hold points** 0 → +R/2 → +R → +R/2 → 0 → −R/2 → −R → −R/2 → 0, each held for 1.2 s and approached from both sides (gravity, bias, static friction);
2. **Constant-speed sweeps** at 0.1 / 0.3 / 0.6 rad/s (viscous and Coulomb friction);
3. **Chirp** 0.2–3 Hz (inertia, damping, latency);
4. **Fast small steps**;

and finally back to the start pose. Speed limit 1.2 rad/s, 0.15 rad kept from the joint limits.

The plan is **checked for self-collision** with the robot meshes (arm vs torso / base / column / head, between the arms, floor) at the measured lift height: joints that would collide get a reduced range; if the working pose or the path into it would collide, the start is refused (R1-A7-D needs a lift of about ≥ 0.3 m; the preview uses 0.35 m).

## 3. R1-A7-D: enter debug mode

The R1-A7-D first needs "Enter debug mode" (releases the vendor motion-control service `ai`, as uni_calib does). The arms then go limp and drop - hold them first. Debug mode is not left automatically after calibration; restart the robot to restore normal control.

## 4. Safety check and start

Before clicking "▶ Start arm excitation", every item of the **Real-robot safety check** must be ticked (confirm again before every start):

- No people or obstacles within the safety radius around the robot (tables etc. removed);
- Remote / e-stop at hand, someone dedicated is watching and can press the e-stop at any time;
- All programs that control the arms (unirobot, xr_teleoperate, keyboard tools, …) are closed;
- The robot is in debug mode (arms not controlled by the vendor service, hanging), robot stands firmly / base not moving;
- The end effector matches the one chosen when connecting, stays in a fixed pose during excitation and holds nothing.

On start a dialog asks once more to confirm the duration, amplitude and max speed. The server checks the ticked items as well; they are valid for this one run only. With "Dry run" ticked the safety check is not shown.

While running, the page shows the current motion, the progress and the real robot's max tracking error; recording starts automatically.

### Stop and e-stop

| Button | Behavior |
|---|---|
| ■ Stop | Hold at the current position, return slowly to the start pose, then release slowly |
| ■ E-stop (bottom right of the page / top bar / excitation panel) | Hold in place then release slowly (no return to the start pose); the base gets zero velocity; all commands sent by this tool stop |

### Safety mechanisms

Only the "Arm excitation" sends joint commands (`rt/lowcmd`) to the real robot; no other function ever does. The commands match unirobot / uni_calib: `rt/lowcmd` at 250 Hz, `mode_pr` 0, `mode_machine` taken from `rt/lowstate`, the gains of unirobot, gravity feed-forward computed from the commanded pose; only the arms are enabled (waist / head hold their measured position), all other motors mode 0.

- Checks before the start: `rt/lowstate` fresh, no other program publishing `rt/lowcmd`, joint readings within the URDF limits;
- Gains ramp in over 1 s;
- Joint data interrupted for 0.3 s while running → release slowly at once;
- Joint deviating from the command by more than "allowed push / kp" (shoulder and elbow 15 N·m, wrist 5 N·m, i.e. 0.08–0.4 rad), velocity above 4 rad/s, another `rt/lowcmd` publisher appearing, "Stop" or "E-stop" pressed → hold in place, (on Stop) return slowly to the start pose, then ramp gains and feed-forward down to 0 and disable everything (the arms hang again);
- When the launcher exits it also holds first and then releases;
- E-stop and tool exit send zero velocity only to the side this tool has commanded, so the operator's remote control is not disturbed.

## 5. Analysis and writing

When the excitation ends, the recording is saved and the **automatic analysis** starts (about 2–3 min the first time for a long recording, cached afterwards). When it finishes you are asked whether to write the identified parameters to the sim config:

- **Write config**: writes `joints` of `robots/sysid/<robot>.py`; the original file is backed up to the recording folder; restart the sim to apply;
- **Not now**: you can write it later from "View analysis" in the recording list.

The analysis (`launcher/arm_fit.py`) subtracts the model torque from the full rigid-body inverse dynamics of the URDF (including coupling and gravity) for each joint and fits by least squares:

| Parameter | Meaning |
|---|---|
| Latency ms | Command latency (the real state is aligned on `rt/lowstate.tick`, removing the network delay; on writing, one sim control step is subtracted and values below 0 are written as 0) |
| Armature kg·m² | PhysX armature |
| Viscous N·m·s/rad, Coulomb N·m | Dynamic friction |
| Static friction N·m | Difference of the holding torques when reaching the same point from both sides |
| Bias N·m | Constant bias |
| Gravity scale | Identified only when the gravity torque varies noticeably during the joint's motion, otherwise merged into the bias |
| R² | Goodness of fit; joints with R² < 0.3 are flagged as a "poor fit" |

"Preview changes" shows the diff that would be written, "Write sim parameters" writes it. An encoder zero offset cannot be identified from joint data alone.

In the simulation the arms of G1-D, R1-A7-D and H2-D execute `rt/lowcmd` like the real motors (torque = kp·(q − q_joint) + kd·(dq − dq_joint) + tau, clipped to the URDF effort limit; disabled motors produce no torque), with the exact gravity load −g(q) applied (`action_provider/arm_gravity.py`). So the sag and lag produced by the same command in sim and on the real robot can be compared directly.

## 6. Verify by replaying in sim

In the recording list click "Replay in sim" for the same recording:

- When no simulation is running, the **empty calibration scene** is started automatically (`Isaac-Calib-Empty-<robot>-<ee>-Joint`: only floor, lights and the robot, with the lift at the real robot's measured height; not in the task list); the replay starts when it is ready, after about 1–3 minutes;
- The recorded real-robot commands are sent to the simulation with their original timing, and the sim response is recorded;
- Click "Analyze" again to see the "sim vs real" table: per joint the range of motion, bias (mean / max), lag (> 0 means the sim lags), correlation, and the real and sim tracking RMS; click a row to see the curves.

Replay once before and once after writing the parameters and check that the tracking gap got smaller. Nothing such as a table may be within the arms' range of motion in the simulated scene, which is why the empty calibration scene is used.

## Recording list

| Column | Description |
|---|---|
| Recording | Recording time (ID) |
| Robot | Robot model |
| Content | Amplitude, number of joints; dry runs are marked "dry run" |
| Duration | Recording duration |
| Sim data | "Replay": sim data from a replay exists |
| Actions | Replay in sim / Analyze (or View analysis) / Delete |

Recordings are stored in `data/launcher/recordings/<id>/` (one raw message file per topic, lossless, can be analyzed / replayed again). The deep link `#rec=<id>` opens the analysis of a recording directly.

## Waist and base parameters

- The **G1-D waist pitch** (`rt/waistpitchcmd`) is also driven like a motor in the simulation; its transmission friction follows `waist_pitch` in `robots/sysid/g1d.py` (14.2 N·m + 0.278 × |upper-body gravity torque|, 3 N·m bias), measured from records of the real waist pitch driven by the remote;
- Latency and acceleration of the base / lift are likewise fixed real-robot response parameters in `robots/sysid/<robot>.py`;

they are not identified on this page. The "Real-robot alignment" switch on the "Launch sim" page decides whether these parameters are used.
