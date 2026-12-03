# Agent

English | [中文](agent_zh.md) · [Back to README](../../README.md#sim-launcher)

Agents (Claude Code, Codex or any MCP client) use the same functions as the web page through MCP: list tasks, launch / stop the sim, read sim and real-robot state, view cameras, move the base and arms, set joints (sim only), analyze calibration data, create tasks from USD. The MCP server (`launcher/mcp_server.py`) starts the launcher automatically when it is not running, so the web page and the agent see the same simulation and the same DDS connection.

The "Agent" page provides the connection setup, real-robot permissions, a tool console and the call log.

![Agent page](../../img/launcher/agent_en.png)

## Page content

| Area | Content |
|---|---|
| Claude Code | A `claude mcp add ...` command with this machine's Python and paths filled in; click "Copy" |
| Other MCP clients | JSON config (`mcpServers`) to copy into the client's config file |
| HTTP API | A `curl` example |
| Real-robot permissions | The "Allow the Agent to drive the real robot's base / lift (domain 0)" switch, plus max linear speed, max angular speed and max duration per command |
| Tool console | Choose a tool, edit the JSON arguments, click "Call"; the result is shown below (image tools show the image) |
| Call log | Time, source, tool and result of every tool call |

## Getting started

Steps 1–3 are done once.

1. **Check that the simulation itself runs.** In the repository folder run `python launcher.py` with the project's Python environment and open `http://127.0.0.1:8090` in a browser. If you can launch a task on the "Launch sim" page, the environment is fine.
2. **Connect the MCP server to the agent.** Copy the command from the Agent page (it already contains this machine's paths and `--url`), or run it by hand (`/path/to/env/bin/python` is the interpreter used in step 1):
   ```bash
   claude mcp add unitree-sim -- /path/to/env/bin/python /path/to/unitree_sim_isaaclab/launcher/mcp_server.py   # Claude Code
   codex  mcp add unitree-sim -- /path/to/env/bin/python /path/to/unitree_sim_isaaclab/launcher/mcp_server.py   # Codex
   ```
3. **Start the agent in the repository folder and check that the tools are connected.**
   - Claude Code: `cd <repo> && claude`, then `/mcp` shows `unitree-sim` as connected.
   - Codex: `cd <repo> && codex -c sandbox_workspace_write.network_access=true` (`codex mcp list` shows `unitree-sim`). Without this option the sandbox blocks the skill scripts from reaching the local launcher.
4. **Let the agent launch the simulation.** Just say: "List the G1-D tasks, launch `Isaac-Supermarket-Shopping-Assistant-G1D-Dex1-Joint` with option `dds_iface: lo`, and wait until it is ready." The first start takes a few minutes. Don't run other heavy GPU jobs while it starts, or the cameras may be black.
5. **Give the task in one sentence.**
   - Picking something up: "Use robot-pick to pick up the apple" (in Claude Code also `/robot-pick pick up the apple`, in Codex `$robot-pick`). This skill (`.claude/skills/robot-pick/`) walks the agent through "find → approach → measure → ask reachability → grasp → confirm".
   - Other tasks (go somewhere, look at a shelf, adjust the lift, …): just say it in natural language; the agent picks the tools following the instructions that come with the MCP server.
6. **Watch the process and the result.**
   - The images the agent takes at each step are in `/tmp/robot_pick/`; open them to see what it saw.
   - The "Call log" on the Agent page records every tool call, and single tools can be called by hand in the "Tool console".
   - When done, tell the agent to "stop the simulation"; if the scene got messed up, say "reset the objects".

When something goes wrong:

| Symptom | What to do |
|---|---|
| Not sure the environment is ready | Run `bash rp env` in `.claude/skills/robot-pick/`: only all `[ok]` means ready, otherwise it says what is missing |
| The agent says a tool is missing | Start a new agent session: the tool list is read only once when connecting |
| The agent reports a pose is unreachable | This is the normal protection: let it change its stand position, adjust the lift or use the other hand; don't make it force the command |
| Camera images are all black | Restart the sim once the GPU is idle |

Only G1-D + Dex1 picking fruit from a basket in the supermarket scene has actually been verified; H2-D, R1-A7-D, picking from shelves, placing and the real robot have not been verified yet (see `.claude/skills/robot-pick/references/EXTEND.md`).

## Tool call sequence

What the agent actually does in step 5 above; follow this order when writing your own agent or debugging by hand in the "Tool console". Look at each result before the next step.

| Step | Tool | Example arguments | What to look at in the result |
|---|---|---|---|
| 1. Choose a task | `list_tasks` | `{"robot": "g1d", "query": "supermarket"}` | Task names |
| 2. Launch | `launch_sim` | `{"task": "<task name>", "options": {"dds_iface": "lo", "device": "cuda"}}` | Returns at once, does not mean ready |
| 3. Wait until ready | `wait_sim_ready` | `{"timeout": 420}` | `summary: running`; call again while it is still starting |
| 4. Read the state | `get_robot_state`, `get_ee_pose` | `{}` | Joints, base odometry, lift height; TCP poses of both hands |
| 5. Look | `get_camera_image` | `{"camera": "head", "info": true}` | Image + `camera_info.views` (intrinsics, distortion, pose of each eye); stop if there is a `warning` |
| 6. Pixel → 3D | `locate_point` | `{"observations": [{"view": <left-eye view>, "pixel": [u, v]}, {"view": <right-eye view>, "pixel": [u, v]}]}` | `point` (base frame), `ray_gap_mm`, `shift_per_pixel_mm` (accuracy) |
| 7. Move the body (if needed) | `check_base_clearance` → `drive_base` (with `obstacles`; the body outline defaults to the robot's URDF over its arm and waist joint limits, `footprint` overrides it) / `move_base` / `set_joint_positions` | `{"obstacles": [{"x": 0.6, "y": 0.1}]}`; `{"forward": 0.3, "obstacles": [...]}` / `{"lift": -1, "duration": 2}` / `{"positions": {"waist_pitch": 0.3}}` | `reached` / `blocked` / `clipped` (a forward drive cut short by the points from step 6); then go back to step 5 and look again |
| 8. Ask reachability | `check_reach` | `{"poses": [{"arm": "left", "pos": [x, y, z], "quat_xyzw": [..]}]}` | `ok` / `edge` / `unreachable` per pose; only go for `ok` |
| 9. Move an arm | `move_ee` | `{"left": {"pos": [x, y, z], "quat_xyzw": [..]}, "right": "hold", "wait": true}` | `status: succeeded` and the position error; without `wait` check with `get_goal` |
| 10. Gripper | `set_gripper` | `{"left": "open"}`, `{"left": "close"}` | Measured opening; `holding: true` = something between the fingers |
| 11. Confirm | `get_ee_pose`, `get_camera_image` | | Pose and image as expected |
| 12. Finish | `release_arms`, `reset_sim`, `stop_sim` | `{}`, `{"kind": "object"}`, `{}` | Release the arms / put objects back (robot stays) / stop the sim |

The details of steps 5–10 for grasping (open → standoff point → measure with the wrist camera → descend along the approach axis → close → lift straight up) are in the skill `.claude/skills/robot-pick/SKILL.md`.

## Conventions

- **Coordinates**: positions in meters, by default in the robot base frame (x forward, y left, z up); angles in radians; orientations as quaternions `[x, y, z, w]`.
- **Hand orientation**: the x axis of the TCP is the approach direction. `[0, 0, 0, 1]` is the hand pointing forward horizontally; rotated 90° about y (`[0, 0.7071, 0, 0.7071]`) it points straight down.
- **The other hand in `move_ee`**: write `"hold"` (keep still). Before moving the base / lift / waist, fix both hands at their current pose with `move_ee`.
- **One motion command at a time.** After a refused or aborted command the robot is not where the next command assumes; read the reason in the result first.
- **`body` of `check_reach`** (`{"lift": .., "waist_pitch": ..}`): asks "could it reach with the body in this pose" without moving the robot.
- **Find with the head camera, measure with the wrist camera**: the head stereo pair is accurate to 1–2 cm at 0.5 m; for the grasp position take one wrist-camera image at each of two positions, then `locate_point`.
- **Don't read the simulator**: with default arguments the tools in the table only use DDS topics, the camera image streams, the calibration file + URDF and the reach policy model. Two exceptions not to use: `frame: "env"` (`move_ee` / `check_reach` / `get_ee_pose`, reads the robot root pose from the simulator) and the `seed` of `reset_sim` (goes through the sim API).
- **Every result has a one-line `summary`**; errors carry an error code and say what to change (error codes: see [Sim control API](sim_control.md#error-codes-and-control-conflicts)). `emergency_stop` stops every command stream.

## Other tools

- **Simulator ground truth and control** (not available on the real robot): `scene_get_objects`, `sim_get_state`, `sim_get_manifest`, `task_get_reward`, `sim_control` / `sim_step` / `sim_set_joint_targets`, `experiment_get_episode`; see [Sim control API](sim_control.md).
- **Cameras**: `get_camera_info` (geometry only, no image).
- **Motion goals**: `get_goal`, `cancel_goal`.
- **Create tasks**: `suggest_robot_poses`, `create_task_from_usd`, `job_status`; see [Create task](create_task.md).
- **Real-robot calibration**: `list_recordings`, `analyze_recording`; see [Real-robot calibration](real_robot_calibration.md).
- **Other**: `sim_status`, `emergency_stop`.

## Real-robot permissions

- `get_robot_state` / `get_camera_image` with `"target": "real"` read the real robot; reading real-robot state and cameras is always allowed.
- By default the agent can only read the real robot. After switching on "Allow the Agent to drive the real robot's base / lift (domain 0)" on the Agent page (asks for confirmation), base / lift commands are limited by the max linear speed, max angular speed and max duration per command set on that page.
- Joint and arm commands are never sent to the real robot.

## HTTP

HTTP can be used directly without MCP:

```bash
curl -s http://127.0.0.1:8090/api/agent/call -H 'Content-Type: application/json' \
     -d '{"name": "list_tasks", "arguments": {"robot": "g1d"}}'
curl -s http://127.0.0.1:8090/api/agent/tools     # all tools and their arguments
```

When the launcher allows other computers with `--host 0.0.0.0`, it generates an access token (it prints the URL with `?token=...` on start): HTTP requests need the header `X-Token: <token>`; the Python SDK reads the environment variable `UNITREE_LAUNCHER_TOKEN`; the MCP server takes the launcher address with `--url`.
