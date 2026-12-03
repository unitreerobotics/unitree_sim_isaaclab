# Agent

[English](agent.md) | 中文 · [返回 README](../../README_zh-CN.md#sim-launcher)

Agent（Claude Code、Codex 或任何 MCP 客户端）通过 MCP 使用与网页相同的功能：查任务、启动 / 停止仿真、读取仿真与真机状态、看相机、移动底盘和手臂、设关节（仅仿真）、分析校准数据、从 USD 创建任务。MCP 服务（`launcher/mcp_server.py`）在启动器未运行时会自动启动它，所以网页和 Agent 看到的是同一个仿真、同一条 DDS 连接。

“Agent”页提供接入配置、真机权限、工具调试和调用记录。

![Agent 页](../../img/launcher/agent_zh.png)

## 页面内容

| 区域 | 内容 |
|---|---|
| Claude Code | 一条 `claude mcp add ...` 命令，已填好本机 Python 和路径，点“复制” |
| 其它 MCP 客户端 | JSON 配置（`mcpServers`），复制到客户端配置文件 |
| HTTP API | 一条 `curl` 示例 |
| 真机权限 | “允许 Agent 控制真机底盘 / 升降（域 0）”开关，以及最大线速度、最大角速度、单次最长时长 |
| 工具调试 | 选择工具、编辑 JSON 参数、点“调用”，下方显示返回结果（图像工具直接显示图片） |
| 调用记录 | 每次工具调用的时间、来源、工具和结果 |

## 新手上路

前 3 步只做一次。

1. **确认仿真本身能跑。** 在仓库目录用项目的 Python 环境执行 `python launcher.py`，浏览器打开 `http://127.0.0.1:8090`，在“启动仿真”页能启动一个任务就说明环境没问题。
2. **把 MCP 服务接到 Agent。** 从 Agent 页复制命令（已带本机路径和 `--url`），或手动执行（`/path/to/env/bin/python` 就是第 1 步用的解释器）：
   ```bash
   claude mcp add unitree-sim -- /path/to/env/bin/python /path/to/unitree_sim_isaaclab/launcher/mcp_server.py   # Claude Code
   codex  mcp add unitree-sim -- /path/to/env/bin/python /path/to/unitree_sim_isaaclab/launcher/mcp_server.py   # Codex
   ```
3. **在仓库目录里启动 Agent，确认工具已连上。**
   - Claude Code：`cd <仓库> && claude`，输入 `/mcp` 能看到 `unitree-sim` 已连接。
   - Codex：`cd <仓库> && codex -c sandbox_workspace_write.network_access=true`（`codex mcp list` 能看到 `unitree-sim`）。不带这个参数，技能脚本访问本机启动器会被沙箱拦住。
4. **让 Agent 启动仿真。** 直接说：“列出 G1-D 的任务，启动 `Isaac-Supermarket-Shopping-Assistant-G1D-Dex1-Joint`，选项 `dds_iface: lo`，等它就绪。”首次启动要几分钟。启动时 GPU 上不要有别的重任务，否则相机可能是黑的。
5. **用一句话下任务。**
   - 抓东西：“用 robot-pick 把苹果拿起来”（Claude Code 也可以 `/robot-pick 把苹果拿起来`，Codex 用 `$robot-pick`）。这个技能（`.claude/skills/robot-pick/`）带着 Agent 走完“找 → 走近 → 测量 → 问可达 → 抓 → 确认”。
   - 其它任务（走到某处、看一眼某个货架、调升降等）：直接用自然语言说，Agent 按 MCP 服务自带的说明选工具。
6. **看过程和结果。**
   - Agent 每一步拍的图在 `/tmp/robot_pick/`，可以打开看它看到了什么。
   - Agent 页的“调用记录”有每次工具调用的记录，也能在“工具调试”里手动调用单个工具。
   - 做完让 Agent “停止仿真”；场景被碰乱了就说“把物体复位”。

出问题时：

| 现象 | 做法 |
|---|---|
| 不确定环境是否就绪 | 在 `.claude/skills/robot-pick/` 下执行 `bash rp env`：全部 `[ok]` 才算就绪，否则它会说明缺什么 |
| Agent 说找不到某个工具 | 重开一次 Agent 会话：工具列表只在连接时读取一次 |
| Agent 报某个位姿到不了 | 这是正常的保护：让它换站位、调升降或换只手，不要让它硬发 |
| 相机图像全黑 | 等 GPU 空闲后重启仿真 |

已实际验证的只有 G1-D + Dex1 在超市场景从筐里抓水果；H2-D、R1-A7-D、货架取物、放置和真机都还没验证（见 `.claude/skills/robot-pick/references/EXTEND.md`）。

## 工具调用流程

上面第 5 步里 Agent 实际做的事；自己写 Agent 或在“工具调试”里手动调试时照这个顺序。每一步看了返回再做下一步。

| 步骤 | 工具 | 参数示例 | 看返回里的什么 |
|---|---|---|---|
| 1. 选任务 | `list_tasks` | `{"robot": "g1d", "query": "supermarket"}` | 任务名 |
| 2. 启动 | `launch_sim` | `{"task": "<任务名>", "options": {"dds_iface": "lo", "device": "cuda"}}` | 立即返回，不代表已就绪 |
| 3. 等就绪 | `wait_sim_ready` | `{"timeout": 420}` | `summary: running`；还在启动就再调一次 |
| 4. 读状态 | `get_robot_state`、`get_ee_pose` | `{}` | 关节、底盘里程计、升降高度；两手 TCP 位姿 |
| 5. 看 | `get_camera_image` | `{"camera": "head", "info": true}` | 图像 + `camera_info.views`（每只眼的内参、畸变、位姿）；有 `warning` 就停 |
| 6. 像素 → 3D | `locate_point` | `{"observations": [{"view": <左眼 view>, "pixel": [u, v]}, {"view": <右眼 view>, "pixel": [u, v]}]}` | `point`（基座系）、`ray_gap_mm`、`shift_per_pixel_mm`（精度） |
| 7. 挪身体（需要时） | `check_base_clearance` → `drive_base`（带 `obstacles`；车身轮廓默认取机器人 URDF 在关节限位下的包络，可用 `footprint` 覆盖）/ `move_base` / `set_joint_positions` | `{"obstacles": [{"x": 0.6, "y": 0.1}]}`；`{"forward": 0.3, "obstacles": [...]}` / `{"lift": -1, "duration": 2}` / `{"positions": {"waist_pitch": 0.3}}` | `reached` / `blocked` / `clipped`（前进被截短，障碍点来自第 6 步）；之后回到第 5 步重新看 |
| 8. 问可达 | `check_reach` | `{"poses": [{"arm": "left", "pos": [x, y, z], "quat_xyzw": [..]}]}` | 每个位姿 `ok` / `edge` / `unreachable`；只走 `ok` |
| 9. 动手臂 | `move_ee` | `{"left": {"pos": [x, y, z], "quat_xyzw": [..]}, "right": "hold", "wait": true}` | `status: succeeded` 和到位误差；不带 `wait` 时用 `get_goal` 查 |
| 10. 夹爪 | `set_gripper` | `{"left": "open"}`、`{"left": "close"}` | 实测开口；`holding: true` = 指间有东西 |
| 11. 确认 | `get_ee_pose`、`get_camera_image` | | 位姿和图像与预期一致 |
| 12. 收尾 | `release_arms`、`reset_sim`、`stop_sim` | `{}`、`{"kind": "object"}`、`{}` | 释放手臂 / 物体回原位（机器人不动）/ 停止仿真 |

抓取时第 5–10 步的细化（开爪 → 后撤点 → 腕部相机测量 → 沿进近轴下探 → 合爪 → 竖直抬起）见技能 `.claude/skills/robot-pick/SKILL.md`。

## 约定

- **坐标**：位置单位米，默认机器人基座系（x 前、y 左、z 上）；角度弧度；姿态是四元数 `[x, y, z, w]`。
- **手的姿态**：TCP 的 x 轴是进近方向。`[0, 0, 0, 1]` 是手水平朝前；绕 y 轴转 90°（`[0, 0.7071, 0, 0.7071]`）是竖直朝下。
- **`move_ee` 的另一只手**写 `"hold"`（保持不动）。挪底盘 / 升降 / 腰之前，先用 `move_ee` 把两只手都固定在当前位姿。
- **一次一个运动命令**。被拒绝或中止时机器人不在下一条命令以为的位置，先看返回里的原因。
- **`check_reach` 的 `body`**（`{"lift": .., "waist_pitch": ..}`）：不动机器人，问“身体换成这个姿态能不能到”。
- **头部相机找，腕部相机量**：头部双目在 0.5 m 处误差 1–2 cm；抓取位置用腕部相机在两个位置各拍一张再 `locate_point`。
- **不读仿真**：上表的工具按默认参数只用 DDS 话题、相机图像流、标定文件 + URDF 和到达策略模型。两个例外不要用：`frame: "env"`（`move_ee` / `check_reach` / `get_ee_pose`，会向仿真读机器人根位姿）和 `reset_sim` 的 `seed`（走仿真接口）。
- **每个返回都有一行 `summary`**；出错时带错误码和该改什么（错误码见[仿真控制接口](sim_control_zh.md#错误码与控制冲突)）。`emergency_stop` 停掉所有命令流。

## 其余工具

- **仿真真值与控制**（真机上没有）：`scene_get_objects`、`sim_get_state`、`sim_get_manifest`、`task_get_reward`、`sim_control` / `sim_step` / `sim_set_joint_targets`、`experiment_get_episode`，见[仿真控制接口](sim_control_zh.md)。
- **相机**：`get_camera_info`（只取几何信息，不取图像）。
- **运动目标**：`get_goal`、`cancel_goal`。
- **创建任务**：`suggest_robot_poses`、`create_task_from_usd`、`job_status`，见[创建任务](create_task_zh.md)。
- **真机校准**：`list_recordings`、`analyze_recording`，见[真机校准](real_robot_calibration_zh.md)。
- **其它**：`sim_status`、`emergency_stop`。

## 真机权限

- `get_robot_state` / `get_camera_image` 带 `"target": "real"` 可读真机；读取真机状态与相机始终允许。
- 默认 Agent 只能读取真机。在 Agent 页打开“允许 Agent 控制真机底盘 / 升降”（会再次确认）后，底盘 / 升降命令受该页设置的最大线速度、最大角速度和单次最长时长约束。
- 关节和手臂命令永远不会发给真机。

## HTTP

不经 MCP 也可以直接用 HTTP：

```bash
curl -s http://127.0.0.1:8090/api/agent/call -H 'Content-Type: application/json' \
     -d '{"name": "list_tasks", "arguments": {"robot": "g1d"}}'
curl -s http://127.0.0.1:8090/api/agent/tools     # 全部工具及参数
```

启动器用 `--host 0.0.0.0` 允许其它电脑访问时会生成访问令牌（启动时打印带 `?token=...` 的地址）：HTTP 请求需带请求头 `X-Token: <令牌>`；Python SDK 读取环境变量 `UNITREE_LAUNCHER_TOKEN`；MCP 服务用 `--url` 指定启动器地址。
