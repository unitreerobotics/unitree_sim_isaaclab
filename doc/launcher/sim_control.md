# Sim control API

English | [中文](sim_control_zh.md) · [Back to README](../../README.md#sim-launcher)

The sim control API (`sim_main.py --sim_api`) lets scripts, Agents and RSI experiments **pause / resume** the simulation, switch to **stepped mode** to advance on demand, **reset with a seed**, and read joints, objects, rewards and termination state from the same control step. The "sim control bar" in the run panel of the Launch sim page is its user interface; the same functions are available through the Python SDK, HTTP and MCP.

## Enabling it

- On by default for teleoperation sims started by the launcher (launch option "Sim control API", can be unticked).
- Off by default when launching from the command line; add `--sim_api` to enable it. Without it, `sim_main.py` behaves exactly as before.

The API runs inside the sim process (`sim_api/server.py`) and only listens on `127.0.0.1:55570` on this machine (change with `--sim_api_port`). Requests are handled between two control steps of the main loop; Isaac Lab is never touched from another thread.

## Sim control bar

Once the sim is ready, a control bar appears at the top of the run panel:

| Control | Purpose |
|---|---|
| Mode tag | Current mode: Real time / Stepped / Paused |
| Status info | `tick`, sim time, `episode` number and seed, step reward / cumulative reward, success, number of active joint targets |
| ⏸ Pause / ▶ Resume | Pause or resume the sim (real-time mode) |
| Real time / Stepped | Switch mode. In stepped mode the sim only advances on request |
| Steps + "Step N" | In stepped mode advance N control steps; the total reward is shown when done |
| Seed + "Reset" | Reset the whole episode with the seed; an empty seed keeps the current one |

## Functions

| Function | Description |
|---|---|
| Manifest | Generated from the running configuration: joint names / limits / defaults, action space, cameras (resolution, intrinsics, mounting pose), reward and termination terms, scene objects, time step, reproducibility info (git commit, Isaac Lab version) |
| State | From the same control step: joint positions / velocities (by joint name), robot root pose, object poses (task frame), rewards (step, per term, episode total), termination terms and success |
| Real-time mode | Default; runs in real time at `--step_hz` (DDS / teleoperation), can be paused / resumed |
| Joint targets | In both real-time and stepped mode: set targets [rad] by joint name; the joints move to the target and hold it (like a real motor holding its last command) until cleared / reset / mode switch; joints not given stay under DDS control. In real-time mode the sim keeps running meanwhile (objects, base inertia); use stepped mode when you need reproducibility |
| Stepped mode | The sim only advances on `step(n)` (not paced in real time, as fast as possible); joint targets can be passed with `step`; for reproducible experiments |
| Seeded reset | `reset(seed)` resets the whole episode; the same seed gives the same random object positions (physics is not guaranteed to be bit-identical) |

## Python SDK

`launcher/client.py` uses only the standard library and can be copied on its own (needs `python launcher.py` running):

```python
from launcher.client import UnitreeSim, SimError

sim = UnitreeSim()                                     # connects to http://127.0.0.1:8090 by default
sim.launch("Isaac-PickPlace-Cylinder-G1D-Dex1-Joint")  # waits until the sim is ready
sim.control("stepped")                                 # pause / resume / realtime / stepped
sim.reset(seed=7)
r = sim.step(100, targets={"left_shoulder_pitch_joint": -0.6})
print(r["reward_sum"], r["state"]["objects"], sim.episode())
sim.stop()
```

Common methods: `tasks()`, `launch()`, `stop()`, `status()`, `manifest()`, `state()`, `control()`, `step()`, `set_joint_targets()`, `reset()`, `episode()`, `objects()`, `reward()`, `robot_state()`, `camera()`, `move_base()`, `emergency_stop()`, plus `call(tool, **arguments)` to call any Agent tool.

## HTTP and MCP

- HTTP: `POST /api/agent/call {"name": "sim_step", "arguments": {"n": 10}}`.
- MCP tools: `sim_get_manifest`, `sim_get_state`, `sim_control`, `sim_step`, `sim_set_joint_targets`, `experiment_get_episode`, `scene_get_objects`, `task_get_reward`, see [Agent](agent.md).

Without `--sim_api`, object poses and rewards fall back to the DDS topics `rt/sim_state` / `rt/rewards_state`; everything else returns `UNSUPPORTED_CAPABILITY`.

## Error codes and control conflicts

All interfaces (HTTP, MCP, SDK, sim control API) use the same error codes, together with a `request_id`:

| Error code | Meaning |
|---|---|
| `INVALID_ARGUMENT` | Wrong arguments |
| `NOT_FOUND` | Task / tool / recording does not exist |
| `UNSUPPORTED_CAPABILITY` | Not supported by the current sim or robot (e.g. `--sim_api` not enabled) |
| `INVALID_SIM_STATE` | The sim is not running, still starting or stopping |
| `CONTROL_CONFLICT` | Another program is publishing the same command topic |
| `TIMEOUT` | Timed out waiting |
| `BACKEND_ERROR` | Back-end error |
| `PERMISSION_DENIED` | Operation not allowed (e.g. an unauthorized real-robot command) |
| `RESOURCE_EXHAUSTED` | Resource in use (e.g. a port) |

The DDS process recognizes command topics that "other programs" (teleoperation, keyboard tools, …) are publishing. Commands from this tool / an Agent to the same topic (joints, base, replay) then return `CONTROL_CONFLICT`; stop the other program first, or pass `force` explicitly. A program that exits normally releases the topic at once; one that is killed releases it after about 10 s (when its DDS lease expires).
