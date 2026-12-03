<div align="center">
  <h1 align="center"> unitree_sim_isaaclab </h1>
  <h3 align="center"> Unitree Robotics </h3>
  <p align="center">
    <a href="README.md"> English </a> | <a >中文</a>
  </p>
  <p align="center">
    <a href="https://discord.gg/ZwcVwxv5rq" target="_blank"><img src="https://img.shields.io/badge/-Discord-5865F2?style=flat&logo=Discord&logoColor=white" alt="Unitree LOGO"></a>
  </p>
</div>

## 重要事情提前说
- 当主分支只支持Isaac Sim6.2以及IsaacLab3.0,如果使用Isaac Sim 4.5 / 5.0 / 5.1请切换到IsaacSim5.1.0分支。
- 环境要求：IsaacSim的最低的安装要求请参考[官方要求](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html)。
- 第一次启动需要等待较长时间：Isaac Sim 需要加载并缓存扩展和着色器，以 URDF 形式提供的机器人会被转换成 USD（之后使用缓存）。
- 仿真器运行起来以后会发送/接收和真实机器人一样的 DDS 话题（DDS domain 1），如果同一网络中有真实机器人运行请注意区分。DDS 的使用可参考 [G1 控制](https://github.com/unitreerobotics/unitree_sdk2_python/tree/master/example/g1)、[Dex3 灵巧手控制](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/dex3/g1_dex3_example.cpp)。
- 项目中提供的权重文件只针对仿真环境测试使用。

## 1、 📖 介绍
本项目基于 Isaac Lab 搭建宇树（Unitree）机器人多任务仿真平台，支持数据采集、回放、生成及模型验证，可配合 [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) 进行遥操作数据采集。项目采用与真实机器人一致的 DDS 通信机制，提高代码通用性与易用性，同时为 Agent、RSI（递归自我改进） 等智能系统提供仿真环境、数据接口与实验验证支持。

支持的机器人：

| 机器人 | `--robot_type` | 末端执行器（手部 DDS 开关） | 说明 |
|---|---|---|---|
| H2-D | `h2d` | Dex1 夹爪，外置接线（`--enable_dex1_dds`） | 轮式底盘、升降、腰部俯仰、头部 |
| R1-A7-D | `r1a7d` | Dex1 夹爪（`--enable_dex1_dds`）/ Dex2-5（无：`rt/lowcmd` 电机 31–34） | 轮式底盘、两级升降、腰部、头部 |
| R1-7A | `r17a` | Dex1 夹爪（`--enable_dex1_dds`）/ Dex2-5（无：`rt/lowcmd` 电机 31 / 32）/ 灵心 O6（`--enable_linkerhand_dds`），均为单左臂 | 固定底座的 7 轴机械臂，装在桌面或立柱上 |
| G1-D | `g1d` | Dex1 夹爪（`--enable_dex1_dds`）/ Dex3（`--enable_dex3_dds`） | 轮式底盘、升降柱、腰部 |
| G1 29 自由度 | `g129` | Dex1 夹爪（`--enable_dex1_dds`）/ Dex3（`--enable_dex3_dds`） | 固定底座；`Wholebody` 任务可行走 |

任务名格式为 `Isaac-<场景>-<机器人>-<末端>[-Table|-Column]-Joint|Wholebody`（`Wholebody`：移动操作，G1 行走），目前的任务包括家庭场景、商超场景以及工厂场景。[仿真启动器](#sim-launcher)列出全部已注册任务及预览图，并由任务自动推导 `--robot_type` 和手部 DDS 开关；命令行用法见[命令行、DDS 与数据](doc/command_line_zh.md)。

## 2、⚙️ 环境配置

| 组件 | 版本 |
|---|---|
| Isaac Sim | 6.2.0（`isaacsim[all,extscache]==6.2.0.0`） |
| Isaac Lab | 3.0.0（tag `v3.0.0`） |
| Python | 3.12 |
| PyTorch | 2.11.0 / torchvision 0.26.0（CUDA 13.0，`cu130`） |
| CycloneDDS | `releases/0.10.x` |
| teleimager（图像服务） | git 子模块 `teleimager/`，`sim` 分支 |

### 2.0 获取代码

图像服务 [teleimager](https://github.com/unitreerobotics/teleimager) 是 git 子模块，克隆时请带上 `--recurse-submodules`：

```bash
git clone --recurse-submodules https://github.com/unitreerobotics/unitree_sim_isaaclab.git
# 已经克隆但没有带子模块：
cd unitree_sim_isaaclab && git submodule update --init --recursive
```

拉取本仓库新版本后，子模块也要同步更新（依赖有变化时重新安装）：

```bash
git pull
git submodule update --init --recursive
pip install -e "./teleimager[server]"
```

如需使用 teleimager `sim` 分支的最新提交（而不是本仓库锁定的版本）：`git submodule update --remote teleimager`。

### 2.1 自动安装（推荐）

```bash
cd unitree_sim_isaaclab
bash auto_setup_env.sh unitree_sim_env --robot g1d   # 必须指定机器人：g129 | h1_2 | g1d | r1a7d | h2d | all（可逗号分隔多个）
                                                     # 末尾可再加 PyTorch 的 CUDA 版本标签，默认 cu130
conda activate unitree_sim_env
```

脚本会初始化 `teleimager` 子模块，在本仓库同级目录克隆 `IsaacLab`（v3.0.0）、`cyclonedds`、`unitree_sdk2_python`，创建 conda 环境并安装所有依赖（包括 `teleimager[server]`），生成图像服务证书并下载资源。

### 2.2 手动安装

请参考 <a href="doc/isaacsim6.2_install_zh.md">Isaac Sim 6.2.0 / Isaac Lab 3.0.0 环境安装步骤</a>。

### 2.3 Docker

```bash
cd unitree_sim_isaaclab
git submodule update --init --recursive                # 镜像从当前目录构建，包括 teleimager 子模块
bash fetch_assets.sh                                   # 资源运行时挂载，不打包进镜像
sudo docker build -t unitree-sim:latest -f Dockerfile .
# 需要代理时: --build-arg http_proxy=http://127.0.0.1:7890 --build-arg https_proxy=http://127.0.0.1:7890
```

镜像基于 `nvidia/cuda:13.0.0-runtime-ubuntu22.04`，包含 Isaac Sim 6.2.0、Isaac Lab 3.0.0、CycloneDDS、unitree_sdk2_python 以及本仓库源码。宿主机需要 NVIDIA 驱动 ≥ 580.65.06 并安装 NVIDIA Container Toolkit。

```bash
xhost +local:docker
sudo docker run --gpus all -it --rm --network host \
  -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /etc/vulkan/icd.d:/etc/vulkan/icd.d:ro -v /usr/share/vulkan/icd.d:/usr/share/vulkan/icd.d:ro \
  -v $(pwd)/assets:/home/code/unitree_sim_isaaclab/assets \
  unitree-sim:latest
# 容器内运行（无显示器的服务器请加 --no_render）:
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-G129-Dex1-Joint --enable_dex1_dds --robot_type g129
```

`--network host` 使 DDS 话题和图像服务端口直接使用宿主机网络。

### 2.4 资源下载

资源按文件从 HuggingFace 数据集 [unitreerobotics/unitree_sim_isaaclab_usds](https://huggingface.co/datasets/unitreerobotics/unitree_sim_isaaclab_usds) 的 `assets/` 目录下载到 `./assets`（`auto_setup_env.sh` 已包含此步骤；包含场景、G1 / H1-2 的 USD 以及 G1-D / R1-A7-D 的 URDF）：

```bash
bash fetch_assets.sh                                   # 全部资源
bash fetch_assets.sh --robot g1d,r1a7d                   # 只下载这些机器人任务需要的资源（auto_setup_env.sh 用的就是这种方式）
bash fetch_assets.sh robots/g1-29dof-dex1-base-fix-usd urdf   # 只下载指定目录（assets/ 下的路径）
```

重复运行只会下载缺失或有更新的文件，本地多出的文件（如 `assets/robots/.urdf_cache`、自己导入的场景）会保留。可用 `HF_ENDPOINT=https://hf-mirror.com` 走镜像。

上传（需要对 `unitreerobotics` 组织有写权限的 token；只传新增/修改的文件，本地缓存不上传）：`HF_TOKEN=hf_xxx bash upload_assets.sh [scenes/kitchen ...]`。

机器人既可以用 USD 也可以用 URDF 描述（`robots/robot_assets.py`）：URDF 会在第一次使用时转换为 USD 并缓存在 `assets/robots/.urdf_cache/`。G1-D 和 R1-A7-D 分别从
`assets/urdf/g1_d_description/g1_d_with_dex1_1.urdf`（G1-D Dex3 使用同目录下的 `g1_d_dex3_1.urdf`）、`assets/urdf/r1_d_description/r1_d_with_dex1_1.urdf`（R1-A7-D Dex2-5 使用同目录下的 `r1_d_with_dex2_5.urdf`）加载；H2-D 从 `assets/urdf/h2d_description/h2d.urdf` 加载，其关节模型（轴向、限位、原点）采用实机控制栈中经真机验证的 H2-D 模型，因此 `rt/lowcmd` / `rt/lowstate` 的关节角与模型关节角 1:1 对应（仅腰 pitch 不同，见[命令行、DDS 与数据](doc/command_line_zh.md)）。R1-7A 机械臂由 `assets/urdf/r1_7a_description` 中的单臂 URDF 组合而成（`robots/r17a_urdf.py`）。

<a id="sim-launcher"></a>

## 3、🖥️ 仿真启动器 Sim Launcher（网页界面，推荐）

一个本地网页工具，把本项目的常用操作集中到一个页面：**启动仿真、创建任务、真机校准、连接 Agent**。

```bash
conda activate unitree_sim_env
python launcher.py                    # 自动打开 http://127.0.0.1:8090
或者
python launcher.py --port 8091 --no-browser
或者
python launcher.py --host 0.0.0.0     # 允许其它电脑访问（会打印带访问令牌的地址）
```

只依赖仿真环境里已有的包（aiohttp、cyclonedds、unitree_sdk2py、numpy、pxr），网页不需要联网。关闭启动器（Ctrl+C）时，由它启动的仿真也会被正常停止。页面左上角的 **中文 | EN** 开关切换界面语言（包括提示和后端返回的信息），选择会被记住。

![仿真启动器：全部任务](img/launcher/launcher_tasks_zh.jpg)

每个功能的使用说明：

| 功能 | 说明 | 文档 |
|---|---|---|
| 启动仿真 | 按机器人 / 末端执行器 / 场景筛选任务并启动；`--robot_type` 和手部 DDS 开关由任务自动推导；启动参数可视化，实时显示命令、启动进度、日志和相机画面；处理已在运行的仿真和端口占用 | [启动仿真](doc/launcher/launch_sim_zh.md) |
| 仿真控制接口 | 暂停 / 继续、步进模式、带种子复位、同步读取关节 / 物体 / 奖励；运行面板控制条、Python SDK、错误码 | [仿真控制接口](doc/launcher/sim_control_zh.md) |
| 创建任务 | 场景 USD + 机器人 / 末端执行器 → 可直接启动的任务（`tools/create_usd_task.py` 的图形界面）；灯光、场景物理检查与自动修复、资源打包、网络子资产 | [创建任务](doc/launcher/create_task_zh.md) |
| 选择机器人位姿 | 在场景俯视图上挑选推荐站位或手动放置机器人，实时碰撞检查 | [选择机器人位姿](doc/launcher/pose_picker_zh.md) |
| 真机校准 | 真机手臂激励（安全检查、急停）→ 自动录制 → 辨识关节延迟 / 惯量 / 摩擦 / 偏置并写入 `robots/sysid/<robot>.py` → 回放到仿真验证 | [真机校准](doc/launcher/real_robot_calibration_zh.md) |
| Agent | 通过 MCP（`launcher/mcp_server.py`）或 HTTP API 让 Claude Code / Codex 等 Agent 操作仿真；新手上路、工具调用流程、真机权限、工具调试 | [Agent](doc/launcher/agent_zh.md) |

本工具只在“手臂激励”时向真机发送关节命令（需逐项安全检查并确认），其它功能从不向真机发送关节命令；Agent 控制真机底盘需在 Agent 页单独授权。

<details>
<summary>启动器代码结构</summary>

| 文件 | 作用 |
|---|---|
| `launcher.py` | 入口 |
| `launcher/server.py` | HTTP 服务与 API |
| `launcher/catalog.py` | 任务目录：机器人 / 末端执行器识别（注册元数据 → 任务名 + `sim_main.py` 参数 → 手动选择）与 `sim_main.py` 命令生成 |
| `launcher/task_registry.py`, `launcher/registry_dump.py` | 读取项目的 gym 注册表（后台 `import tasks`，带缓存） |
| `launcher/robot_profiles.py` | 机器人 / 末端执行器：启动参数、DDS 话题、电机名、底盘编码 |
| `launcher/sim.py`, `launcher/jobs.py`, `launcher/ports.py` | 仿真与后台任务进程管理（日志、进程组停止）、端口占用检查 |
| `launcher/task_builder.py` | 创建任务（调用 `tools/create_usd_task.py`）、场景俯视图与推荐站位（调用 `tools/usd_task/topview.py`，结果缓存在 `data/launcher/topview/`）、文件浏览 |
| `launcher/dds_worker.py`, `launcher/dds_link.py` | 唯一的 DDS 进程（同时连接域 1 仿真和域 0 真机：监控、录制、回放、激励、急停）及其管理 |
| `launcher/arm_excite.py`, `launcher/arm_fit.py`, `launcher/calib.py` | 手臂激励规划、关节辨识、校准分析与 sysid 写回 |
| `launcher/agent_tools.py`, `launcher/mcp_server.py` | Agent 工具与 MCP 服务 |
| `launcher/client.py` | Python SDK（仅标准库） |
| `launcher/errors.py` | 统一错误码 |
| `launcher/sim_api_client.py`, `sim_api/server.py` | 仿真控制接口的客户端与仿真进程内的服务端（`sim_main.py --sim_api`） |
| `launcher/web/` | 网页界面（`i18n.js`：中英文切换） |

DDS 放在独立子进程里，是因为 CycloneDDS 的域在同一进程内不能重建（换机器人 / 网卡时重启该进程即可），也避免 DDS 故障影响界面。
</details>

## 4、📚 命令行与开发

日常使用以仿真启动器为主。直接运行 `sim_main.py` 或做开发时参考：

| 文档 | 内容 |
|---|---|
| [命令行、DDS 与数据](doc/command_line_zh.md) | `sim_main.py` 命令与参数、各机器人的 DDS 话题、相机与图像服务端口、键盘测试脚本、数据回放与数据生成 |
| [相机内外参（标定文件）](doc/camera_calibration_zh.md) | 用 [uni_calib](https://github.com/unitreerobotics/uni_calib)标定工具标定真机相机，标定文件的格式、指定方式、各机器人使用哪些项、缺失时的回退 |
| [任务开发](doc/task_development_zh.md) | 代码结构、手动添加并注册新任务的步骤 |
| [Isaac Sim 6.2 / Isaac Lab 3.0 安装](doc/isaacsim6.2_install_zh.md) | 手动安装步骤 |

### 📋 TODO List
- ⬜ 优化MCP服务以及添加任务的skill
- ⬜ 持续增加新的任务场景
- ⬜ 持续进行代码优化

## 🙏 鸣谢

该代码基于以下开源代码库构建。请访问以下链接查看各自的许可证：

1. https://github.com/isaac-sim/IsaacLab
2. https://github.com/isaac-sim/IsaacSim
3. https://github.com/zeromq/pyzmq
4. https://github.com/unitreerobotics/unitree_sdk2_python
