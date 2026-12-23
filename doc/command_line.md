# Command line, DDS and data

English | [中文](command_line_zh.md) · [Back to README](../README.md)

Running `sim_main.py` directly from a terminal (the [Sim Launcher](../README.md#sim-launcher) builds the same command for you), the DDS interface of each robot, the image server, the keyboard test scripts, data replay and data generation.

## 1. Launching from the command line

```bash
# H2-D + Dex1 gripper (wired externally: rt/dex1/*)
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-H2D-Dex1-Joint --enable_dex1_dds --robot_type h2d
# R1-A7-D + Dex1 gripper
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-R1A7D-Dex1-Joint --enable_dex1_dds --robot_type r1a7d
# R1-A7-D + Dex2-5 (the hands are motors of rt/lowcmd: no hand DDS flag)
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-R1A7D-Dex2_5-Joint --robot_type r1a7d
# R1-7A arm (one left arm): Dex1, Dex2-5, LinkerHand O6
python sim_main.py --device cpu --task Isaac-PickPlace-RedBlock-R17A-Dex1-Joint --enable_dex1_dds --robot_type r17a
python sim_main.py --device cpu --task Isaac-PickPlace-RedBlock-R17A-Dex2_5-Joint --robot_type r17a
python sim_main.py --device cpu --task Isaac-Stack-RgyBlock-R17A-O6-Joint --enable_linkerhand_dds --robot_type r17a
# mounting: -Table- (arm base on the table top) or -Column- (arm base on a column next to the table)
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-R17A-Dex1-Column-Joint --enable_dex1_dds --robot_type r17a
# G1-D + Dex1 gripper
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-G1D-Dex1-Joint --enable_dex1_dds --robot_type g1d
# G1-D + Dex3
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-G1D-Dex3-Joint --enable_dex3_dds --robot_type g1d
# G1 29-DoF + Dex1 gripper
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-G129-Dex1-Joint --enable_dex1_dds --robot_type g129
# G1 29-DoF + Dex3
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-G129-Dex3-Joint --enable_dex3_dds --robot_type g129
# G1 Wholebody (walking)
python sim_main.py --device cpu --task Isaac-Move-Cylinder-G129-Dex1-Wholebody --enable_dex1_dds --robot_type g129
```

Main arguments:
- `--task`: task name (all tasks are listed in the Sim Launcher).
- `--robot_type`: `g129` | `h1_2` | `g1d` | `r1a7d` | `r17a` | `h2d`. Selects the body DDS and the action mapping; it must match the robot of the task.
- `--enable_dex1_dds` / `--enable_dex3_dds` / `--enable_inspire_dds`: enable DDS for the Dex1 gripper / Dex3 hand / Inspire hand (only one at a time).
- `--enable_linkerhand_dds`: enable DDS for the LinkerHand O6 (`rt/linkerhand/*`, R1-7A O6 tasks).
- `--enable_wholebody_dds`: enable the locomotion commands (switched on automatically for `Wholebody` tasks).
- `--camera_calib <file>`: camera calibration file (see [2](#2-cameras-and-image-server)). If the file is missing or incomplete, the robot's default file in `calib/` is used (`$UNITREE_CAMERA_CALIB` works the same way).
- `--camera_include` / `--camera_exclude`: comma-separated camera names to enable / disable (default: head stereo pair + both wrist cameras).
- `--no_render`: run without the Sim window and enable the WebRTC livestream (use this inside Docker / on a headless server); view it with the [Isaac Sim WebRTC Streaming Client](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/manual_livestream_clients.html).
- `--device cpu`: run physics on the CPU (recommended for the teleoperation tasks).
- `--render_fps` (default 30): rendering rate of the cameras and the viewport, in simulation time; the control loop keeps running at `--step_hz`. Higher = smoother images, slower simulation.
- `--physx_substeps`: subdivide physics without changing the control period. CUDA Dex1 tasks on G1-D, R1-A7-D and R1-7A split a default `5 ms` step into two `2.5 ms` steps. CPU and other tasks keep their original step. Use `--physx_substeps 1` to opt out or `--physics_dt` to set the timestep explicitly.
- `--render_sync`: wait for the GPU at every render (exactly synchronous images, slower). By default an image may be one render old.
- `--image_server_in_process`: run the image server in the simulator process (old behaviour; by default it runs in its own process).
- `--view_camera` (`auto` | `world` | `follow` | `none`): viewport camera at start-up. `world` = fixed overview camera `/World/PerspectiveCamera`, `follow` = chase camera close behind and above the robot's head `/World/FollowCamera` (follows position and heading; when a wall or object is between robot and camera it moves in front of it and rises to look over the head), `auto` = `follow` for mobile robots (G1-D, R1-A7-D, `Wholebody` tasks), else `world`. Both can be selected any time in the viewport camera menu; they are plain USD cameras and cost nothing while not viewed.
- `--sim_api` (off by default): simulation API on `127.0.0.1:--sim_api_port` (default 55570) for agents, scripts and RSI experiments (`sim_api/server.py`): pause / resume, `--sim_api_mode stepped` (the simulation advances only on request, optionally with joint targets), reset with a seed, synchronous robot / object / reward / termination state, episode information and a manifest generated from the running configuration. Use it through the Sim Launcher (MCP, HTTP, Python SDK `launcher/client.py`). Without the flag nothing changes.

DDS topics per robot (domain 1):

| Robot | Body | End effector | Base / lift |
|---|---|---|---|
| G1 / H1-2 | `rt/lowcmd`, `rt/lowstate` (unitree_hg) | `rt/dex1/{left,right}/*`, `rt/dex3/{left,right}/*`, `rt/inspire/*` | `Wholebody`: `rt/run_command/cmd` (see `send_commands_keyboard.py`, `send_commands_8bit.py`) |
| G1-D | `rt/lowcmd`, `rt/lowstate` (waist yaw 12, arms 15–28; waist pitch: `rt/waistpitchcmd` → `rt/waistpitchstate`, also lowstate 13/14, lowcmd 13 when enabled) | Dex1: lowcmd/lowstate 31 (left) / 33 (right), or `rt/dex1/{left,right}/*`; Dex3: `rt/dex3/{left,right}/*` | `rt/cmd_vel_no_limit`, `rt/cmd_hispeed` → `rt/hispeed_state`, `rt/slamware_ros_sdk_server_node/odom` |
| H2-D | `rt/lowcmd`, `rt/lowstate` (arms 15–28, head 29 / 30; the waist pitch is not on them: `rt/waistpitchcmd` → `rt/waistpitchstate`) | Dex1, wired externally: `rt/dex1/{left,right}/*` | `rt/cmd_vel_no_limit`, `rt/cmd_hispeed` → `rt/hispeed_state`, `rt/agv/odom` |
| R1-A7-D | `rt/lowcmd`, `rt/lowstate` (column 12, waist 13, arms 15–28, head 29/30) | Dex1: lowcmd/lowstate 31 (left) / 33 (right), or `rt/dex1/{left,right}/*`; Dex2-5: lowcmd/lowstate 31 / 32 (left fingers, thumb), 33 / 34 (right fingers, thumb), torque only | `rt/cmd_vel` (normalized) → `rt/state_vel`, `rt/height_state`, `rt/height_alarm` |

G1-D / R1-A7-D use the same DDS layout as the real robots: the Dex1 grippers are lowcmd motors 31 / 33 (or `rt/dex1/*`); the G1-D waist pitch is commanded on `rt/waistpitchcmd`.

Dex2-5 tendon hands (R1-A7-D): two torque-only motors per hand, lowcmd 31 / 32 (left) and 33 / 34 (right); only `tau` is used (±0.3 Nm, positive closes). A grasped object stays in the hand at zero torque until an opening torque is sent. Details: `robots/dex2_5_hand.py`.

H2-D (same interface as the real robot / unirobot `body.h2_d_flagship`): the waist pitch is a `unitree_hg` `MotorCmd_` / `MotorState_` with the sign of the real waist interface (flexion = bending forward is positive, i.e. DDS q = −joint position of `h2d.urdf`; range 0 … 2 rad) and follows the real speed-limited profile (≤ 0.24 rad/s). The lift height of `rt/hispeed_state` / `rt/cmd_hispeed` is 0 … 0.45 m above the lowest position (joint `waist_heave_joint` = height − 0.45). The base / lift response is the one identified on the real G1-D (`robots/sysid/h2d.py`) until the H2-D is measured. The Dex1 grippers use the G1 `rt/dex1/*` messages (q 0 closed … 5.4 open); head pitch is positive up.

R1-7A (one left arm): joints J1–J7 are lowcmd / lowstate motors 0–6; Dex1 and Dex2-5 as the R1-A7-D left hand; the LinkerHand O6 uses `rt/linkerhand/left/cmd` / `state`. Add `-Table-` or `-Column-` before `-Joint` in the task name to choose the mounting.

The simulated R1-A7-D runs in the fixed mid speed gear (full-scale `rt/cmd_vel` = 1.0 m/s).

The base and lift respond like the real robots (dead time, acceleration / deceleration limits, lag), with parameters identified on the real robots: see `robots/sysid/`.

## 2. Cameras and image server

The simulator publishes its camera images through the image server [teleimager](https://github.com/unitreerobotics/teleimager) (git submodule `teleimager/`, branch `sim`; simulator config `teleimager_server_isaacsim.yaml` bundled in the package, override with `$TELEIMAGER_CONFIG`), the same interface as the real robot's image server, so [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) can connect directly (set the image server IP in xr_teleoperate to the machine running the simulation).

| Camera | ZMQ | WebRTC (https) |
|---|---|---|
| head (stereo, 1280×480 side by side) | 55555 | 60001 |
| left wrist | 55556 | 60002 |
| right wrist | 55557 | 60003 |

- The head is a stereo camera. Intrinsics, distortion, stereo extrinsics and the wrist hand-eye poses are read from the calibration file (`--camera_calib`, format described in [Camera intrinsics and extrinsics](camera_calibration.md)). Values that are missing or don't belong to the simulated robot fall back to the camera mounts of the robot's URDF / USD. Calibration and file format: [Camera intrinsics and extrinsics](camera_calibration.md).
- The image server stops at startup with an error if one of its ports is already in use. Ports in the ephemeral range can be taken by other programs; reserve them with
  `sudo sysctl -w net.ipv4.ip_local_reserved_ports=55555-55557,55570,60000-60003` (add it to `/etc/sysctl.conf` to keep it).
- The WebRTC pages use the self-signed certificate in `~/.config/teleimager/` (created by `auto_setup_env.sh`; if missing, the one in `~/.config/xr_teleoperate/` is used); accept it in the browser the first time.

## 3. Keyboard test scripts

To try a robot without an XR device, start the simulation ([1](#1-launching-from-the-command-line) or the Sim Launcher) and then run in another terminal of the same environment:

```bash
python tools/g1_keyboard_teleop.py --hand dex1     # G1: arms + hands (dex1 / dex3 / inspire)
python tools/g1d_keyboard_teleop.py                # G1-D: base, lift, waist, arms, grippers
python tools/h2d_keyboard_teleop.py                  # H2-D: base, lift, waist pitch, head, arms, grippers
python tools/r1a7d_keyboard_teleop.py                # R1-A7-D: base, lift, waist, head, arms, Dex1 grippers / Dex2-5 hands
python tools/r17a_keyboard_teleop.py                 # R1-7A: arm and Dex1 / Dex2-5 / O6 (detected from the task)
```

The teleop scripts can keep running across simulator restarts: while there is no `rt/lowstate` they command nothing, and when a simulator (re)starts they take their targets from its current pose first (`tools/teleop_sync.py`), so the targets of a previous session (e.g. a turned waist) are not applied to the new robot.

`r1a7d_keyboard_teleop.py` detects the end effector from the running task (`rt/sim_state`); `--hand dex1` / `--hand dex2_5` selects it by hand. With Dex2-5 hands Z / X and C / V apply a closing / opening torque while held; after Z / C is released the hand keeps holding the object, X / V opens it.

The simulated Dex2-5 hands have a headless test (no DDS, about 3 minutes; `TEST ok / FAIL` lines, exit code 0 if all passed): torque control, the lowstate values of motors 31–34, grasping the cylinder with each hand and holding it after the torque is released, environment reset.

```bash
python tools/dex2_5_test.py --device cpu --viz none
```

The R1-7A robots have one as well (about 5 minutes for the three robots): the arm follows lowcmd motors 0–6, the Dex1 / Dex2-5 / O6 commands and the lowstate / hand state values.

```bash
python tools/r17a_test.py --device cpu --viz none
```

The keyboard scripts publish the same DDS topics as xr_teleoperate. The hands are moved in Cartesian space (inverse kinematics in `tools/arm_ik.py`):

| Keys | Action |
|---|---|
| I / K, J / L, U / O | hand forward / back, left / right, up / down |
| [ / ], ; / ', , / . | roll, pitch, yaw |
| TAB | switch hand: left / right / both (mirrored) |
| P | back to the start pose |
| Z / X, C / V | left / right gripper close / open |
| W / S, A / D | base forward / back, turn (G1-D, R1-A7-D, H2-D) |
| R / F, SPACE | lift up / down, stop base and lift (G1-D, R1-A7-D, H2-D) |
| T / G, Y / H | G1-D: waist pitch / yaw; R1-A7-D: head pitch / yaw; H2-D: waist pitch (T / G), head up / down (Y / H) |
| Q / E | R1-A7-D: waist yaw; H2-D: head yaw |
| ESC | quit |

## 4. Data replay

```bash
python sim_main.py --device cpu --task Isaac-Stack-RgyBlock-G129-Dex1-Joint --enable_dex1_dds --robot_type g129 \
    --replay_data --file_path "/path/to/xr_teleoperate/teleop/utils/data"
```
- `--replay_data`: replay a recorded dataset.
- `--file_path`: dataset directory (format recorded by [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate)).

Task-discrete rewards can be read with `get_step_reward_value`.

## 5. Data generation

During replay, lighting and camera parameters can be changed and images re-captured, to generate more diverse visual data for augmentation.

```bash
python sim_main.py --device cpu --task Isaac-Stack-RgyBlock-G129-Dex1-Joint --enable_dex1_dds --robot_type g129 \
    --replay_data --file_path "/path/to/xr_teleoperate/teleop/utils/data" --generate_data --generate_data_dir "./data2"
```
- `--generate_data`: generate new data; `--generate_data_dir`: output directory.
- `--rerun_log`: log with rerun during generation.
- `--modify_light` / `--modify_camera`: modify the lighting / camera parameters (adjust `update_light` / `batch_augment_cameras_by_name` in `sim_main.py`).

Tune and test these parameters carefully before generating data at scale.
