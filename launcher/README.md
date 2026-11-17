# Unitree Sim Launcher（仿真启动器）

一个本地 Web 工具，把本项目的常用操作集中到一个页面里：**启动仿真、创建任务、真机校准、连接 Agent**。

```bash
conda activate unitree_sim_env        # Isaac Lab 环境（本机为 sim_isaaclab）
python launcher.py                    # 自动打开 http://127.0.0.1:8090
python launcher.py --port 8091 --no-browser
python launcher.py --host 0.0.0.0     # 允许其它电脑访问（会打印带访问令牌的地址）
```

只依赖仿真环境里已有的包（aiohttp、cyclonedds、unitree_sdk2py、numpy、pxr），网页不需要联网。
关闭启动器（Ctrl+C）时，由它启动的仿真也会被正常停止。

## 1. 启动仿真

左侧顶部是两个下拉框：**机器人类型**、**末端执行器**（选项由检测到的任务自动生成，带任务数量；无法识别的任务归在“未识别”）。它们既是筛选条件，也表示当前要启动的机器人 / 末端：选下拉框即筛选任务，点选任务则两个下拉框自动切换为该任务识别出的机器人 / 末端。再按场景筛选或搜索，中间点选任务卡片，右侧设置参数后点“启动仿真”。右侧显示识别结果（`--robot_type`、手部开关及依据）；只有无法识别或点“识别不对？”时才需要手动指定。

- 自动推导 `--robot_type` 和手部 DDS 开关（`--enable_dex1_dds` 等），不会再出现任务与机器人类型不匹配；
- 常用参数可视化：CPU/GPU、窗口 / 无窗口推流、初始视角、启用哪些相机、R1-A7-D 速度档位、遥操作 / 数据回放 / 数据生成；
- 实时显示完整命令（可复制到终端使用）、启动阶段进度、日志（错误高亮、可过滤）、相机画面；
- 记住上次参数，“最近启动”一键重开；
- 同一时间只运行一个仿真（所有仿真共用 DDS 域 1 和图像端口）。检测到其它终端启动的仿真时会提示，并可一键停止；
- 深链接：`http://127.0.0.1:8090/#task=Isaac-PickPlace-Cylinder-G1D-Dex1-Joint`、`#robot=g1d`、`#tab=calib`。

### 新增任务 / 机器人 / 末端执行器时

任务列表来自**项目的 gym 注册表**：启动器在后台执行 `import tasks`（和 `sim_main.py` 一样的注册过程，包括循环注册的任务，不启动 Isaac Sim，约 5 s），结果按 `tasks/`、`robots/` 的文件修改时间缓存；文件一变自动重新读取，读取完成前用源码静态扫描顶替。导入出错时左下角会显示错误（这种错误也会让 `sim_main.py` 启动失败）。

每个任务的 `--robot_type` 和手部开关按以下顺序确定：

1. 注册时的元数据（可选；`tools/create_usd_task.py` 生成的任务会自动带上）：
   ```python
   gym.register(id="Isaac-Kitchen-G1D-Dex1-Joint", entry_point="isaaclab.envs:ManagerBasedRLEnv",
                kwargs={"env_cfg_entry_point": KitchenG1DDex1EnvCfg,
                        "unitree": {"robot_type": "g1d", "end_effector": "dex1"}})
   ```
2. 任务名 `Isaac-<场景>-<机器人>-<末端>[-Table|-Column]-Joint|Wholebody`：机器人标签与 `sim_main.py` 的 `--robot_type` 可选值匹配（不区分大小写，`H12-27dof → h1_2` 为别名），手部开关取 `sim_main.py` 中存在的 `--enable_<末端>_dds`（别名：`O6 → --enable_linkerhand_dds`，`Dex2_5 → 无`）；
3. 都识别不了时，在配置面板手动选一次（之后记住；识别有误时也可以点“修改”）。

因此：新增**任务**不用改启动器；新增**机器人**只要加进 `sim_main.py` 的 `--robot_type`，新增**末端执行器**只要 `sim_main.py` 有 `--enable_<名称>_dds`。`launcher/robot_profiles.py` 只提供中文名、电机序号名、移动底盘与校准等细节；没有这些条目的机器人照样能启动、监控 `rt/lowcmd` / `rt/lowstate`、录制。

## 2. 创建任务（场景 USD + 机器人 + 末端执行器）

图形界面版的 `tools/create_usd_task.py`（生成的任务放在 `tasks/usd_tasks/<名称>_<机器人>/`，该包会自动导入其中所有任务，所以生成任务只新增文件，不修改任何已有文件）：选择场景 USD（内置文件浏览器）→ 勾选机器人+末端组合（G1 29-DoF Dex1/Dex3/Inspire、G1-D Dex1/Dex3、R1-A7-D Dex1/Dex2-5）→ 任务名、机器人站位（自动：USD 中名为 `RobotBase` 的 prim 或场景中部的空地；或手动 x / y / 朝向）→ “分析场景”（不写文件）或“生成任务”。可选生成后无界面检查并渲染预览图。生成的任务立即出现在“启动仿真”页，点“去启动”直接跳转。

## 3. 真机校准（仿真 DDS 域 1 ↔ 真机 DDS 域 0）

1. **连接**：选择机器人、末端执行器、连接真机的网卡（域 0）。仿真始终是域 1。不选网卡则只连仿真。
2. **实时监控**：两侧各话题的频率、底盘速度 / 升降高度、关节逐个对比（仿真 − 真机）。
3. **采集**
   - *被动录制*：操作员用遥控器 / 遥操作驱动真机，本工具只读录制；可选“镜像”把真机命令实时转发给仿真，得到同输入下的对比数据；
   - *底盘激励*（G1-D、R1-A7-D）：按标准阶跃序列驱动底盘 / 升降并自动录制；发给真机前需逐次勾选安全确认，速度有硬上限，右上角“急停”随时可用；
   - *回放到仿真*：把一段真机录制中的命令按原时序发给正在运行的仿真并录下仿真响应。
4. **分析**：底盘 / 升降用仿真里**同一个模型**（`action_provider/base_response.py`：死区时间 → 增益 → 加 / 减速限制 → 一阶滞后，状态晚 `odom_latency` 发布）拟合真机数据，给出当前参数与拟合参数、误差对比和曲线；关节给出偏差、RMS、最大误差、时间差、跟踪误差。
5. **写入**：勾选要采用的轴，预览 diff 后写入 `robots/sysid/<robot>.py`（原文件备份在录制目录），重启仿真生效。关节误差只做报告，不自动改仿真参数。

录制保存在 `data/launcher/recordings/<id>/`（每个话题一个原始消息文件，无损，可重复分析 / 回放）。

**安全**：本工具从不向真机发送关节命令（`rt/lowcmd`）；底盘命令有速度上限，且真机自身有命令超时；急停和工具退出时只对本工具发过命令的一侧发送零速度，不会干扰操作员的遥控。

## 4. 仿真控制接口（`sim_main.py --sim_api`）

由启动器启动的遥操作仿真默认带 `--sim_api`（启动选项“仿真控制接口”，可关闭；命令行启动时默认关闭，不加该参数时 `sim_main.py` 行为完全不变）。它运行在仿真进程内（`sim_api/server.py`），只监听本机 `127.0.0.1:55570`，请求在主循环两个控制步之间处理（不跨线程操作 Isaac Lab）：

| 功能 | 说明 |
|---|---|
| 能力清单 | 由运行配置生成：关节名 / 限位 / 默认值、动作空间、相机（分辨率、内参、安装位姿）、奖励与终止项、场景物体、时间步长、可复现信息（git commit、Isaac Lab 版本） |
| 状态 | 同一控制步的关节位置 / 速度（按关节名）、机器人根位姿、物体位姿（任务坐标系）、奖励（单步、分项、episode 累计）、终止项与成功 |
| 实时模式 | 默认；与原来一样按 `--step_hz` 运行（DDS / 遥操作），可暂停 / 继续 |
| 步进模式 | 仿真只在 `step(n)` 时前进（不按实时节拍，尽快执行）；可附带关节目标 [rad]，目标保持到清除 / 复位 / 切回实时；未指定的关节仍由 DDS 控制 |
| 带种子复位 | `reset(seed)` 复位整个 episode；相同种子得到相同的物体随机位置（物理不保证逐位一致） |

运行面板里有对应的控制条（暂停 / 继续、实时 / 步进、步进 N、按种子复位，实时显示 tick、episode、奖励、成功）。

### Python SDK

`launcher/client.py` 只用标准库，可单独拷贝使用：

```python
from launcher.client import UnitreeSim, SimError

sim = UnitreeSim()                                     # 需要 python launcher.py 在运行
sim.launch("Isaac-PickPlace-Cylinder-G1D-Dex1-Joint")  # 等到仿真就绪
sim.control("stepped")
sim.reset(seed=7)
r = sim.step(100, targets={"left_shoulder_pitch_joint": -0.6})
print(r["reward_sum"], r["state"]["objects"], sim.episode())
sim.stop()
```

### 错误码与控制冲突

所有接口（HTTP、MCP、SDK、仿真控制接口）使用同一套错误码：`INVALID_ARGUMENT`、`NOT_FOUND`、`UNSUPPORTED_CAPABILITY`、`INVALID_SIM_STATE`、`CONTROL_CONFLICT`、`TIMEOUT`、`BACKEND_ERROR`、`PERMISSION_DENIED`、`RESOURCE_EXHAUSTED`，并附 `request_id`。

DDS 进程会识别“其它程序”（遥操作、键盘工具等）正在发布的命令话题（监控页显示“外部发布 ×N”）。此时本工具 / Agent 向同一话题发命令（关节、底盘、镜像、回放）会返回 `CONTROL_CONFLICT`，需要先停掉对方，或显式 `force`。正常退出的程序立即释放；被强杀的程序约 10 s 后（DDS 租约到期）释放。

## 5. Agent

Agent 通过 MCP 或 HTTP API 使用与界面相同的功能（查任务、启动 / 停止仿真、等待就绪、读取仿真 / 真机状态、获取相机图像、复位（可带种子）、移动底盘、设关节（仅仿真）、急停、分析录制、从 USD 创建任务），以及仿真控制接口（能力清单、同步状态、暂停 / 步进、关节目标、episode 信息、物体位姿、奖励）。没有开启 `--sim_api` 时，物体位姿和奖励退回读取 DDS 话题 `rt/sim_state` / `rt/rewards_state`，其余仿真控制工具返回 `UNSUPPORTED_CAPABILITY`。

```bash
claude mcp add unitree-sim -- /path/to/env/bin/python /path/to/unitree_sim_isaaclab/launcher/mcp_server.py
```

MCP 服务在启动器未运行时会自动启动它，所以界面和 Agent 看到的是同一个仿真、同一条 DDS 连接。Agent 页可以复制配置、调试每个工具、查看调用记录。默认 Agent 只能读取真机；在 Agent 页打开“允许 Agent 控制真机底盘”后，底盘 / 升降命令受该页设置的速度和时长上限约束，关节命令始终只发给仿真。

HTTP：`POST /api/agent/call {"name": "<tool>", "arguments": {...}}`，`GET /api/agent/tools` 列出全部工具及参数。

## 结构

| 文件 | 作用 |
|---|---|
| `launcher.py` | 入口 |
| `launcher/server.py` | HTTP 服务与 API |
| `launcher/catalog.py` | 任务目录：机器人 / 末端执行器识别（注册元数据 → 任务名 + `sim_main.py` 参数 → 手动选择）与 `sim_main.py` 命令生成 |
| `launcher/task_registry.py`, `launcher/registry_dump.py` | 读取项目的 gym 注册表（后台 `import tasks`，带缓存） |
| `launcher/robot_profiles.py` | 机器人 / 末端执行器：启动参数、DDS 话题、电机名、底盘编码 |
| `launcher/sim.py`, `launcher/jobs.py` | 仿真与后台任务进程管理（日志、进程组停止） |
| `launcher/task_builder.py` | 创建任务（调用 `tools/create_usd_task.py`）与文件浏览 |
| `launcher/dds_worker.py` | 唯一的 DDS 进程：同时连接域 1（仿真）和域 0（真机）；监控、录制、镜像、回放、激励、急停 |
| `launcher/dds_link.py` | 启动器侧管理 DDS 进程与录制 |
| `launcher/calib.py` | 校准分析、sysid 拟合与写回 |
| `launcher/agent_tools.py`, `launcher/mcp_server.py` | Agent 工具与 MCP 服务 |
| `launcher/client.py` | Python SDK（仅标准库） |
| `launcher/errors.py` | 统一错误码 |
| `launcher/sim_api_client.py` | 仿真控制接口客户端（ZMQ，本机） |
| `sim_api/server.py` | 仿真进程内的控制接口（`sim_main.py --sim_api`） |
| `action_provider/action_provider_api.py` | 步进模式的关节目标覆盖（叠加在原 action provider 之上） |
| `launcher/web/` | 网页界面 |

DDS 放在独立子进程里，是因为 CycloneDDS 的域在同一进程内不能重建（换机器人 / 网卡时重启该进程即可），也避免 DDS 故障影响界面。
