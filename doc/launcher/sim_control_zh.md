# 仿真控制接口

[English](sim_control.md) | 中文 · [返回 README](../../README_zh-CN.md#sim-launcher)

仿真控制接口（`sim_main.py --sim_api`）让脚本、Agent 和 RSI 实验能**暂停 / 继续**仿真、切换到**步进模式**按需前进、**带种子复位**，并在同一个控制步里读取关节、物体、奖励和终止状态。启动仿真页运行面板上的“仿真控制条”就是它的界面；同样的功能也可以通过 Python SDK、HTTP 和 MCP 使用。

## 开启

- 启动器启动的遥操作仿真默认开启（启动参数“仿真控制接口”，可取消勾选）。
- 命令行启动时默认关闭，加 `--sim_api` 开启；不加时 `sim_main.py` 的行为完全不变。

接口运行在仿真进程内（`sim_api/server.py`），只监听本机 `127.0.0.1:55570`（`--sim_api_port` 可改）。请求在主循环的两个控制步之间处理，不跨线程操作 Isaac Lab。

## 仿真控制条

仿真就绪后，运行面板顶部出现一行控制条：

| 控件 | 作用 |
|---|---|
| 模式标签 | 当前模式：实时 / 步进 / 已暂停 |
| 状态信息 | `tick`、仿真时间、`episode` 编号与种子、单步奖励 / 累计奖励、是否成功、生效的关节目标数量 |
| ⏸ 暂停 / ▶ 继续 | 暂停或继续仿真（实时模式） |
| 实时 / 步进 | 切换模式。步进模式下仿真只在请求时前进 |
| 步数 + “步进 N” | 步进模式下前进 N 个控制步，完成后提示奖励合计 |
| 种子 + “复位” | 按种子复位整个 episode；种子留空表示沿用当前种子 |

## 功能

| 功能 | 说明 |
|---|---|
| 能力清单 | 由运行配置生成：关节名 / 限位 / 默认值、动作空间、相机（分辨率、内参、安装位姿）、奖励与终止项、场景物体、时间步长、可复现信息（git commit、Isaac Lab 版本） |
| 状态 | 同一控制步的关节位置 / 速度（按关节名）、机器人根位姿、物体位姿（任务坐标系）、奖励（单步、分项、episode 累计）、终止项与成功 |
| 实时模式 | 默认；按 `--step_hz` 实时运行（DDS / 遥操作），可暂停 / 继续 |
| 关节目标 | 实时和步进模式都可用：按关节名设目标 [rad]，关节移动到目标并保持（与真机电机保持最后一条命令一致），直到清除 / 复位 / 切换模式；未指定的关节仍由 DDS 控制。实时模式下仿真同时继续运行（物体、底盘惯性），需要可复现时用步进模式 |
| 步进模式 | 仿真只在 `step(n)` 时前进（不按实时节拍，尽快执行），可在 `step` 中附带关节目标；用于可复现的实验 |
| 带种子复位 | `reset(seed)` 复位整个 episode；相同种子得到相同的物体随机位置（物理不保证逐位一致） |

## Python SDK

`launcher/client.py` 只用标准库，可单独拷贝使用（需要 `python launcher.py` 在运行）：

```python
from launcher.client import UnitreeSim, SimError

sim = UnitreeSim()                                     # 默认连接 http://127.0.0.1:8090
sim.launch("Isaac-PickPlace-Cylinder-G1D-Dex1-Joint")  # 等到仿真就绪
sim.control("stepped")                                 # pause / resume / realtime / stepped
sim.reset(seed=7)
r = sim.step(100, targets={"left_shoulder_pitch_joint": -0.6})
print(r["reward_sum"], r["state"]["objects"], sim.episode())
sim.stop()
```

常用方法：`tasks()`、`launch()`、`stop()`、`status()`、`manifest()`、`state()`、`control()`、`step()`、`set_joint_targets()`、`reset()`、`episode()`、`objects()`、`reward()`、`robot_state()`、`camera()`、`move_base()`、`emergency_stop()`，以及调用任意 Agent 工具的 `call(tool, **arguments)`。

## HTTP 与 MCP

- HTTP：`POST /api/agent/call {"name": "sim_step", "arguments": {"n": 10}}`。
- MCP 工具：`sim_get_manifest`、`sim_get_state`、`sim_control`、`sim_step`、`sim_set_joint_targets`、`experiment_get_episode`、`scene_get_objects`、`task_get_reward`，见 [Agent](agent_zh.md)。

没有开启 `--sim_api` 时，物体位姿和奖励退回读取 DDS 话题 `rt/sim_state` / `rt/rewards_state`，其余返回 `UNSUPPORTED_CAPABILITY`。

## 错误码与控制冲突

所有接口（HTTP、MCP、SDK、仿真控制接口）使用同一套错误码，并附 `request_id`：

| 错误码 | 含义 |
|---|---|
| `INVALID_ARGUMENT` | 参数不对 |
| `NOT_FOUND` | 任务 / 工具 / 录制不存在 |
| `UNSUPPORTED_CAPABILITY` | 当前仿真或机器人不支持（例如没开 `--sim_api`） |
| `INVALID_SIM_STATE` | 仿真没运行、还在启动或正在停止 |
| `CONTROL_CONFLICT` | 其它程序正在发布同一命令话题 |
| `TIMEOUT` | 等待超时 |
| `BACKEND_ERROR` | 后端出错 |
| `PERMISSION_DENIED` | 未允许的操作（例如未授权的真机命令） |
| `RESOURCE_EXHAUSTED` | 资源被占用（例如端口） |

DDS 进程会识别“其它程序”（遥操作、键盘工具等）正在发布的命令话题。此时本工具 / Agent 向同一话题发命令（关节、底盘、回放）会返回 `CONTROL_CONFLICT`，需要先停掉对方，或显式传 `force`。正常退出的程序立即释放；被强杀的程序约 10 s 后（DDS 租约到期）释放。
