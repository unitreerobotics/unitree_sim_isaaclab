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
- Isaac Sim 4.5 / 5.0 / 5.1请切换到IsaacSim5.1.0分支。
- 环境要求：IsaacSim的最低的安装要求请参考[官方要求](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html)。
- 第一次启动需要等待较长时间：Isaac Sim 需要加载并缓存扩展和着色器，以 URDF 形式提供的机器人会被转换成 USD（之后使用缓存）。
- 仿真器运行起来以后会发送/接收和真实机器人一样的 DDS 话题（DDS domain 1），如果同一网络中有真实机器人运行请注意区分。DDS 的使用可参考 [G1 控制](https://github.com/unitreerobotics/unitree_sdk2_python/tree/master/example/g1)、[Dex3 灵巧手控制](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/dex3/g1_dex3_example.cpp)。
- 项目中提供的权重文件只针对仿真环境测试使用。

## 1、 📖 介绍
本项目基于 Isaac Lab 搭建宇树（Unitree）机器人多任务仿真平台，支持数据采集、回放、生成及模型验证，可配合 [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) 进行遥操作数据采集。项目采用与真实机器人一致的 DDS 通信机制，提高代码通用性与易用性，同时为 Agent、RSI（递归自我改进） 等智能系统提供仿真环境、数据接口与实验验证支持。

支持的机器人：

| 机器人 | `--robot_type` | 末端执行器 | 说明 |
|---|---|---|---|
| H2-D | `h2d` | Dex1 夹爪（外置接线） | 轮式底盘、升降、腰部俯仰、头部 |
| R1-A7-D | `r1a7d` | Dex1 夹爪 / Dex2-5 | 轮式底盘、两级升降、腰部、头部 |
| R1-7A | `r17a` | Dex1 夹爪 / Dex2-5 / 灵心 O6（均为单左臂） | 固定底座的 7 轴机械臂，装在桌面或立柱上 |
| G1-D | `g1d` | Dex1 夹爪 / Dex3 | 轮式底盘、升降柱、腰部 |
| G1 29 自由度 | `g129` | Dex1 夹爪 / Dex3 | 固定底座；`Wholebody` 任务可行走 |

各机器人的任务场景如下（列为任务，行为机器人，— 表示暂无该任务），名称中带有 `Wholebody` 的任务可以进行移动操作（G1 行走）。

<table>
  <tr>
    <th>机器人</th>
    <th align="center">抓取放置<br/>圆柱</th>
    <th align="center">抓取放置<br/>红色方块</th>
    <th align="center">堆叠<br/>红绿黄方块</th>
    <th align="center">红色方块<br/>放入抽屉</th>
    <th align="center">移动圆柱<br/>（行走）</th>
  </tr>
  <tr>
    <th align="left">H2-D<br/>Dex1</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-H2D-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-H2D-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-H2D-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-H2D-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-H2D-Dex1-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-H2D-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Pick-Redblock-Into-Drawer-H2D-Dex1-Joint.jpg" width="128" alt="Isaac-Pick-Redblock-Into-Drawer-H2D-Dex1-Joint"/></td>
    <td align="center">—</td>
  </tr>
  <tr>
    <th align="left">R1-A7-D<br/>Dex1</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-R1A7D-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-R1A7D-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-R1A7D-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-R1A7D-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-R1A7D-Dex1-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-R1A7D-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Pick-Redblock-Into-Drawer-R1A7D-Dex1-Joint.jpg" width="128" alt="Isaac-Pick-Redblock-Into-Drawer-R1A7D-Dex1-Joint"/></td>
    <td align="center">—</td>
  </tr>
  <tr>
    <th align="left">R1-A7-D<br/>Dex2-5</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-R1A7D-Dex2_5-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-R1A7D-Dex2_5-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-R1A7D-Dex2_5-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-R1A7D-Dex2_5-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-R1A7D-Dex2_5-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-R1A7D-Dex2_5-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Pick-Redblock-Into-Drawer-R1A7D-Dex2_5-Joint.jpg" width="128" alt="Isaac-Pick-Redblock-Into-Drawer-R1A7D-Dex2_5-Joint"/></td>
    <td align="center">—</td>
  </tr>
  <tr>
    <th align="left">R1-7A<br/>Dex1</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-R17A-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-R17A-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-R17A-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-R17A-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-R17A-Dex1-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-R17A-Dex1-Joint"/></td>
    <td align="center">—</td>
    <td align="center">—</td>
  </tr>
  <tr>
    <th align="left">R1-7A<br/>Dex2-5</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-R17A-Dex2_5-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-R17A-Dex2_5-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-R17A-Dex2_5-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-R17A-Dex2_5-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-R17A-Dex2_5-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-R17A-Dex2_5-Joint"/></td>
    <td align="center">—</td>
    <td align="center">—</td>
  </tr>
  <tr>
    <th align="left">R1-7A<br/>O6</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-R17A-O6-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-R17A-O6-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-R17A-O6-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-R17A-O6-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-R17A-O6-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-R17A-O6-Joint"/></td>
    <td align="center">—</td>
    <td align="center">—</td>
  </tr>
  <tr>
    <th align="left">G1-D<br/>Dex1</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-G1D-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-G1D-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-G1D-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-G1D-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-G1D-Dex1-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-G1D-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Pick-Redblock-Into-Drawer-G1D-Dex1-Joint.jpg" width="128" alt="Isaac-Pick-Redblock-Into-Drawer-G1D-Dex1-Joint"/></td>
    <td align="center">—</td>
  </tr>
  <tr>
    <th align="left">G1-D<br/>Dex3</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-G1D-Dex3-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-G1D-Dex3-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-G1D-Dex3-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-G1D-Dex3-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-G1D-Dex3-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-G1D-Dex3-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Pick-Redblock-Into-Drawer-G1D-Dex3-Joint.jpg" width="128" alt="Isaac-Pick-Redblock-Into-Drawer-G1D-Dex3-Joint"/></td>
    <td align="center">—</td>
  </tr>
  <tr>
    <th align="left">G1<br/>Dex1</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-G129-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-G129-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-G129-Dex1-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-G129-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-G129-Dex1-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-G129-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Pick-Redblock-Into-Drawer-G129-Dex1-Joint.jpg" width="128" alt="Isaac-Pick-Redblock-Into-Drawer-G129-Dex1-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Move-Cylinder-G129-Dex1-Wholebody.jpg" width="128" alt="Isaac-Move-Cylinder-G129-Dex1-Wholebody"/></td>
  </tr>
  <tr>
    <th align="left">G1<br/>Dex3</th>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-Cylinder-G129-Dex3-Joint.jpg" width="128" alt="Isaac-PickPlace-Cylinder-G129-Dex3-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-PickPlace-RedBlock-G129-Dex3-Joint.jpg" width="128" alt="Isaac-PickPlace-RedBlock-G129-Dex3-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Stack-RgyBlock-G129-Dex3-Joint.jpg" width="128" alt="Isaac-Stack-RgyBlock-G129-Dex3-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Pick-Redblock-Into-Drawer-G129-Dex3-Joint.jpg" width="128" alt="Isaac-Pick-Redblock-Into-Drawer-G129-Dex3-Joint"/></td>
    <td align="center" width="128"><img src="./img/tasks/Isaac-Move-Cylinder-G129-Dex3-Wholebody.jpg" width="128" alt="Isaac-Move-Cylinder-G129-Dex3-Wholebody"/></td>
  </tr>
</table>

任务名（`--task`）及对应参数：

| 任务名 | 机器人 | `--robot_type` | 手部 DDS 参数 |
|---|---|---|---|
| `Isaac-PickPlace-Cylinder-H2D-Dex1-Joint` | H2-D · Dex1 | `h2d` | `--enable_dex1_dds` |
| `Isaac-PickPlace-RedBlock-H2D-Dex1-Joint` | H2-D · Dex1 | `h2d` | `--enable_dex1_dds` |
| `Isaac-Stack-RgyBlock-H2D-Dex1-Joint` | H2-D · Dex1 | `h2d` | `--enable_dex1_dds` |
| `Isaac-Pick-Redblock-Into-Drawer-H2D-Dex1-Joint` | H2-D · Dex1 | `h2d` | `--enable_dex1_dds` |
| `Isaac-PickPlace-Cylinder-R1A7D-Dex1-Joint` | R1-A7-D · Dex1 | `r1a7d` | `--enable_dex1_dds` |
| `Isaac-PickPlace-RedBlock-R1A7D-Dex1-Joint` | R1-A7-D · Dex1 | `r1a7d` | `--enable_dex1_dds` |
| `Isaac-Stack-RgyBlock-R1A7D-Dex1-Joint` | R1-A7-D · Dex1 | `r1a7d` | `--enable_dex1_dds` |
| `Isaac-Pick-Redblock-Into-Drawer-R1A7D-Dex1-Joint` | R1-A7-D · Dex1 | `r1a7d` | `--enable_dex1_dds` |
| `Isaac-PickPlace-Cylinder-R1A7D-Dex2_5-Joint` | R1-A7-D · Dex2-5 | `r1a7d` | —（lowcmd 31–34 号电机） |
| `Isaac-PickPlace-RedBlock-R1A7D-Dex2_5-Joint` | R1-A7-D · Dex2-5 | `r1a7d` | —（lowcmd 31–34 号电机） |
| `Isaac-Stack-RgyBlock-R1A7D-Dex2_5-Joint` | R1-A7-D · Dex2-5 | `r1a7d` | —（lowcmd 31–34 号电机） |
| `Isaac-Pick-Redblock-Into-Drawer-R1A7D-Dex2_5-Joint` | R1-A7-D · Dex2-5 | `r1a7d` | —（lowcmd 31–34 号电机） |
| `Isaac-PickPlace-Cylinder-R17A-Dex1-Joint` | R1-7A · Dex1 | `r17a` | `--enable_dex1_dds` |
| `Isaac-PickPlace-Cylinder-R17A-Dex2_5-Joint` | R1-7A · Dex2-5 | `r17a` | —（lowcmd 31 / 32 号电机） |
| `Isaac-PickPlace-Cylinder-R17A-O6-Joint` | R1-7A · 灵心 O6 | `r17a` | `--enable_linkerhand_dds` |
| `Isaac-PickPlace-RedBlock-R17A-Dex1-Joint` | R1-7A · Dex1 | `r17a` | `--enable_dex1_dds` |
| `Isaac-PickPlace-RedBlock-R17A-Dex2_5-Joint` | R1-7A · Dex2-5 | `r17a` | —（lowcmd 31 / 32 号电机） |
| `Isaac-PickPlace-RedBlock-R17A-O6-Joint` | R1-7A · 灵心 O6 | `r17a` | `--enable_linkerhand_dds` |
| `Isaac-Stack-RgyBlock-R17A-Dex1-Joint` | R1-7A · Dex1 | `r17a` | `--enable_dex1_dds` |
| `Isaac-Stack-RgyBlock-R17A-Dex2_5-Joint` | R1-7A · Dex2-5 | `r17a` | —（lowcmd 31 / 32 号电机） |
| `Isaac-Stack-RgyBlock-R17A-O6-Joint` | R1-7A · 灵心 O6 | `r17a` | `--enable_linkerhand_dds` |
| `Isaac-PickPlace-Cylinder-G1D-Dex1-Joint` | G1-D · Dex1 | `g1d` | `--enable_dex1_dds` |
| `Isaac-PickPlace-RedBlock-G1D-Dex1-Joint` | G1-D · Dex1 | `g1d` | `--enable_dex1_dds` |
| `Isaac-Stack-RgyBlock-G1D-Dex1-Joint` | G1-D · Dex1 | `g1d` | `--enable_dex1_dds` |
| `Isaac-Pick-Redblock-Into-Drawer-G1D-Dex1-Joint` | G1-D · Dex1 | `g1d` | `--enable_dex1_dds` |
| `Isaac-PickPlace-Cylinder-G1D-Dex3-Joint` | G1-D · Dex3 | `g1d` | `--enable_dex3_dds` |
| `Isaac-PickPlace-RedBlock-G1D-Dex3-Joint` | G1-D · Dex3 | `g1d` | `--enable_dex3_dds` |
| `Isaac-Stack-RgyBlock-G1D-Dex3-Joint` | G1-D · Dex3 | `g1d` | `--enable_dex3_dds` |
| `Isaac-Pick-Redblock-Into-Drawer-G1D-Dex3-Joint` | G1-D · Dex3 | `g1d` | `--enable_dex3_dds` |
| `Isaac-PickPlace-Cylinder-G129-Dex1-Joint` | G1 29-DoF · Dex1 | `g129` | `--enable_dex1_dds` |
| `Isaac-PickPlace-RedBlock-G129-Dex1-Joint` | G1 29-DoF · Dex1 | `g129` | `--enable_dex1_dds` |
| `Isaac-Stack-RgyBlock-G129-Dex1-Joint` | G1 29-DoF · Dex1 | `g129` | `--enable_dex1_dds` |
| `Isaac-Pick-Redblock-Into-Drawer-G129-Dex1-Joint` | G1 29-DoF · Dex1 | `g129` | `--enable_dex1_dds` |
| `Isaac-Move-Cylinder-G129-Dex1-Wholebody` | G1 29-DoF · Dex1 | `g129` | `--enable_dex1_dds` |
| `Isaac-PickPlace-Cylinder-G129-Dex3-Joint` | G1 29-DoF · Dex3 | `g129` | `--enable_dex3_dds` |
| `Isaac-PickPlace-RedBlock-G129-Dex3-Joint` | G1 29-DoF · Dex3 | `g129` | `--enable_dex3_dds` |
| `Isaac-Stack-RgyBlock-G129-Dex3-Joint` | G1 29-DoF · Dex3 | `g129` | `--enable_dex3_dds` |
| `Isaac-Pick-Redblock-Into-Drawer-G129-Dex3-Joint` | G1 29-DoF · Dex3 | `g129` | `--enable_dex3_dds` |
| `Isaac-Move-Cylinder-G129-Dex3-Wholebody` | G1 29-DoF · Dex3 | `g129` | `--enable_dex3_dds` |

## 2、⚙️ 环境配置与运行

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
`assets/urdf/g1_d_description/g1_d_with_dex1_1.urdf`（G1-D Dex3 使用同目录下的 `g1_d_dex3_1.urdf`）、`assets/urdf/r1_d_description/r1_d_with_dex1_1.urdf`（R1-A7-D Dex2-5 使用同目录下的 `r1_d_with_dex2_5.urdf`）加载；H2-D 从 `assets/urdf/h2d_description/h2d.urdf` 加载，其关节模型（轴向、限位、原点）采用实机控制栈中经真机验证的 H2-D 模型，因此 `rt/lowcmd` / `rt/lowstate` 的关节角与模型关节角 1:1 对应（仅腰 pitch 不同，见下）。R1-7A 机械臂由 `assets/urdf/r1_7a_description` 中的单臂 URDF 组合而成（`robots/r17a_urdf.py`）。

### 仿真启动器（网页界面，推荐）

```bash
python launcher.py        # 自动打开 http://127.0.0.1:8090
```

一个页面完成全部流程（说明见 <a href="launcher/README.md">launcher/README.md</a>）：按机器人 / 末端执行器 / 场景筛选任务并启动（`--robot_type` 和手部 DDS 开关由任务自动推导；实时日志、启动进度、相机画面）；用场景 USD + 机器人 / 末端执行器创建任务（`tools/create_usd_task.py` 的图形界面）；在仿真（DDS 域 1）旁连接真机（DDS 域 0，选择网卡），同时监控两边、录制、把真机命令镜像到仿真、把录制回放到仿真、执行底盘激励序列，并把底盘 / 升降响应拟合写入 `robots/sysid/<robot>.py`；通过 MCP（`launcher/mcp_server.py`）或 HTTP API 连接 Agent。本工具从不向真机发送关节命令。

### 2.5 遥操作

```bash
# H2-D + Dex1 夹爪（外置接线：rt/dex1/*）
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-H2D-Dex1-Joint --enable_dex1_dds --robot_type h2d
# R1-A7-D + Dex1 夹爪
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-R1A7D-Dex1-Joint --enable_dex1_dds --robot_type r1a7d
# R1-A7-D + Dex2-5（手是 rt/lowcmd 里的电机，不需要手部 DDS 参数）
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-R1A7D-Dex2_5-Joint --robot_type r1a7d
# R1-7A 机械臂（单左臂）：Dex1、Dex2-5、灵心 O6
python sim_main.py --device cpu --task Isaac-PickPlace-RedBlock-R17A-Dex1-Joint --enable_dex1_dds --robot_type r17a
python sim_main.py --device cpu --task Isaac-PickPlace-RedBlock-R17A-Dex2_5-Joint --robot_type r17a
python sim_main.py --device cpu --task Isaac-Stack-RgyBlock-R17A-O6-Joint --enable_linkerhand_dds --robot_type r17a
# 安装方式：-Table-（臂座在桌面上）或 -Column-（臂座在桌边的立柱上）
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-R17A-Dex1-Column-Joint --enable_dex1_dds --robot_type r17a
# G1-D + Dex1 夹爪
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-G1D-Dex1-Joint --enable_dex1_dds --robot_type g1d
# G1-D + Dex3
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-G1D-Dex3-Joint --enable_dex3_dds --robot_type g1d
# G1 29 自由度 + Dex1 夹爪
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-G129-Dex1-Joint --enable_dex1_dds --robot_type g129
# G1 29 自由度 + Dex3
python sim_main.py --device cpu --task Isaac-PickPlace-Cylinder-G129-Dex3-Joint --enable_dex3_dds --robot_type g129
# G1 Wholebody（行走）
python sim_main.py --device cpu --task Isaac-Move-Cylinder-G129-Dex1-Wholebody --enable_dex1_dds --robot_type g129
```

主要参数：
- `--task`：任务名称，见上表。
- `--robot_type`：`g129` | `h1_2` | `g1d` | `r1a7d` | `r17a` | `h2d`，决定机身 DDS 与动作映射，需与任务中的机器人一致。
- `--enable_dex1_dds` / `--enable_dex3_dds` / `--enable_inspire_dds`：分别开启二指夹爪 / 三指灵巧手 / Inspire 手的 DDS（只能选一个）。
- `--enable_linkerhand_dds`：开启灵心 O6 手的 DDS（`rt/linkerhand/*`，R1-7A O6 任务）。
- `--enable_wholebody_dds`：开启移动控制指令（`Wholebody` 任务会自动开启）。
- `--camera_calib <文件>`：相机标定文件（见 2.6）。默认：`$UNITREE_CAMERA_CALIB` 或 `robots/uniclib_calibration.json`。
- `--camera_include` / `--camera_exclude`：逗号分隔的相机名，开启 / 关闭对应相机（默认：头部双目 + 左右腕部相机）。
- `--no_render`：不启动 Sim 窗口并开启 WebRTC 视频流（Docker / 无显示器服务器上使用），可以用 [Isaac Sim WebRTC Streaming Client](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/manual_livestream_clients.html) 查看画面。
- `--device cpu`：物理仿真运行在 CPU 上（遥操作任务推荐）。
- `--render_fps`（默认 30）：相机和视窗的渲染频率（按仿真时间计），控制循环仍按 `--step_hz` 运行。调高画面更流畅，但仿真会变慢。
- `--render_sync`：每次渲染都等待 GPU 完成（图像严格同步，但更慢）。默认不等待，图像最多晚一帧。
- `--image_server_in_process`：图像服务和仿真跑在同一进程（旧行为；默认在独立进程中运行）。
- `--view_camera`（`auto` | `world` | `follow` | `none`）：启动时视窗使用的相机。`world` 为固定的整体视角 `/World/PerspectiveCamera`；`follow` 为机器人后上方的跟随相机 `/World/FollowCamera`（跟随位置和朝向）；`auto` 时可移动机器人（G1-D、R1-A7-D、`Wholebody` 任务）用 `follow`，其余用 `world`。两个视角都可以随时在视窗的相机菜单里切换；它们是普通 USD 相机，不被查看时不产生渲染开销。
- `--sim_api`（默认关闭）：在 `127.0.0.1:--sim_api_port`（默认 55570）开启仿真控制接口（`sim_api/server.py`），供 Agent、脚本和 RSI 实验使用：暂停 / 继续、`--sim_api_mode stepped`（仿真只在请求时前进，可附带关节目标）、带种子复位、同步读取机器人 / 物体 / 奖励 / 终止状态、episode 信息，以及由运行配置生成的能力清单。通过仿真启动器使用（MCP、HTTP、Python SDK `launcher/client.py`）。不加该参数时行为完全不变。

各机器人使用的 DDS 话题（domain 1）：

| 机器人 | 机身 | 末端执行器 | 底盘 / 升降 |
|---|---|---|---|
| G1 / H1-2 | `rt/lowcmd`、`rt/lowstate`（unitree_hg） | `rt/dex1/{left,right}/*`、`rt/dex3/{left,right}/*`、`rt/inspire/*` | `Wholebody`：`rt/run_command/cmd`（见 `send_commands_keyboard.py`、`send_commands_8bit.py`） |
| G1-D | `rt/lowcmd`、`rt/lowstate`（腰 yaw 12，手臂 15–28；腰 pitch：`rt/waistpitchcmd` → `rt/waistpitchstate`，lowstate 13/14 同时上报，lowcmd 13 启用时也生效） | Dex1：lowcmd/lowstate 31（左）/ 33（右），或 `rt/dex1/{left,right}/*`；Dex3：`rt/dex3/{left,right}/*` | `rt/cmd_vel_no_limit`、`rt/cmd_hispeed` → `rt/hispeed_state`、`rt/slamware_ros_sdk_server_node/odom` |
| H2-D | `rt/lowcmd`、`rt/lowstate`（手臂 15–28，头 29 / 30；腰 pitch 不在其中：`rt/waistpitchcmd` → `rt/waistpitchstate`） | Dex1，外置接线：`rt/dex1/{left,right}/*` | `rt/cmd_vel_no_limit`、`rt/cmd_hispeed` → `rt/hispeed_state`、`rt/agv/odom` |
| R1-A7-D | `rt/lowcmd`、`rt/lowstate`（升降柱 12，腰 13，手臂 15–28，头 29/30） | Dex1：lowcmd/lowstate 31（左）/ 33（右），或 `rt/dex1/{left,right}/*`；Dex2-5：lowcmd/lowstate 31 / 32（左手四指、拇指）、33 / 34（右手四指、拇指），纯力矩 | `rt/cmd_vel`（归一化）→ `rt/state_vel`、`rt/height_state`、`rt/height_alarm` |

G1-D / R1-A7-D 的 DDS 布局与真机一致：Dex1 夹爪为 lowcmd 31 / 33 号电机（也可用 `rt/dex1/*`）；G1-D 腰 pitch 用 `rt/waistpitchcmd` 控制。

Dex2-5 腱绳手（R1-A7-D）：每只手两个纯力矩电机，lowcmd 31 / 32（左）、33 / 34（右），只读取 `tau`（±0.3 Nm，正值闭合）。抓住的物体在零力矩时保持握持，发张开力矩才会松开。细节见 `robots/dex2_5_hand.py`。

H2-D（接口与真机 / unirobot 的 `body.h2_d_flagship` 一致）：腰 pitch 为 `unitree_hg` 的 `MotorCmd_` / `MotorState_`，符号与真机腰接口一致（屈曲即前弯为正，即 DDS q = −`h2d.urdf` 关节角；范围 0 … 2 rad），并按真机的限速曲线运动（≤ 0.24 rad/s）。`rt/hispeed_state` / `rt/cmd_hispeed` 的升降高度是相对最低位置的 0 … 0.45 m（关节 `waist_heave_joint` = 高度 − 0.45）。底盘 / 升降响应在 H2-D 实测前沿用 G1-D 真机辨识的参数（`robots/sysid/h2d.py`）。Dex1 夹爪使用 G1 的 `rt/dex1/*` 消息（q 0 闭合 … 5.4 张开）；头 pitch 正值为抬头。

R1-7A（单条左臂）：关节 J1–J7 对应 lowcmd / lowstate 0–6 号；Dex1、Dex2-5 与 R1-A7-D 左手相同；灵心 O6 使用 `rt/linkerhand/left/cmd` / `state`。在任务名的 `-Joint` 前加 `-Table-` 或 `-Column-` 可选择安装方式。

R1-A7-D 速度档：`UNITREE_R1A7D_GEAR=low|mid|high`（默认 `low`）。

底盘和升降按真机辨识出的响应仿真（延迟、加减速限幅、滞后），参数见 `robots/sysid/`。

### 2.6 相机与图像服务

仿真的相机图像通过图像服务 [teleimager](https://github.com/unitreerobotics/teleimager)（git 子模块 `teleimager/`，`sim` 分支；仿真配置 `teleimager_server_isaacsim.yaml` 随包提供，可用 `$TELEIMAGER_CONFIG` 覆盖）发布，接口与真机图像服务一致，[xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) 可直接连接（把 xr_teleoperate 中图像服务的 IP 改成运行仿真的机器 IP）。

| 相机 | ZMQ | WebRTC（https） |
|---|---|---|
| 头部（双目，左右拼接 1280×480） | 55555 | 60001 |
| 左腕 | 55556 | 60002 |
| 右腕 | 55557 | 60003 |

- 头部为双目相机。内参、畸变、双目外参以及腕部手眼位姿从标定文件读取（`--camera_calib`，格式同 `robots/uniclib_calibration.json`）。标定文件中缺少的、或与仿真机器人不匹配的参数，会使用机器人 URDF / USD 中的相机安装位置。
- 如果图像服务的端口已被占用，启动时会直接报错退出。这些端口位于临时端口范围，可能被其他程序占用，可以预留：
  `sudo sysctl -w net.ipv4.ip_local_reserved_ports=55555-55557,60001-60003`（写入 `/etc/sysctl.conf` 可永久生效）。
- WebRTC 页面使用 `~/.config/teleimager/` 中的自签名证书（`auto_setup_env.sh` 会生成；不存在时使用 `~/.config/xr_teleoperate/` 中的证书），首次访问需要在浏览器中信任该证书。

### 2.7 键盘测试脚本

没有 XR 设备时，可以先启动仿真（2.5），再在同一环境的另一个终端运行：

```bash
python tools/g1_keyboard_teleop.py --hand dex1     # G1：手臂 + 手（dex1 / dex3 / inspire）
python tools/g1d_keyboard_teleop.py                # G1-D：底盘、升降柱、腰、手臂、夹爪
python tools/h2d_keyboard_teleop.py                  # H2-D：底盘、升降、腰俯仰、头、手臂、夹爪
python tools/r1a7d_keyboard_teleop.py                # R1-A7-D：底盘、升降柱、腰、头、手臂、Dex1 夹爪 / Dex2-5 手
python tools/r17a_keyboard_teleop.py                 # R1-7A：机械臂和 Dex1 / Dex2-5 / O6（按任务自动识别）
```

`r1a7d_keyboard_teleop.py` 会根据正在运行的任务（`rt/sim_state`）自动识别末端执行器，也可以用 `--hand dex1` / `--hand dex2_5` 手动指定。Dex2-5 手：Z / X、C / V 按住时施加闭合 / 张开力矩；松开 Z / C 后手继续握住物体，用 X / V 张开。

仿真的 Dex2-5 手有一个无界面测试（不需要 DDS，约 3 分钟；输出 `TEST ok / FAIL` 行，全部通过时退出码为 0）：力矩控制、lowstate 31–34 号电机的数值、左右手分别抓取圆柱并在松开力矩后继续握住、环境重置。

```bash
python tools/dex2_5_test.py --device cpu --viz none
```

R1-7A 机械臂也有对应的测试（三种机器人约 5 分钟）：手臂跟随 lowcmd 0–6 号电机、Dex1 / Dex2-5 / O6 的指令，以及 lowstate 和手部状态的数值。

```bash
python tools/r17a_test.py --device cpu --viz none
```

键盘脚本发布与 xr_teleoperate 相同的 DDS 话题。手在笛卡尔空间中移动（逆运动学见 `tools/arm_ik.py`）：

| 按键 | 功能 |
|---|---|
| I / K、J / L、U / O | 手 前 / 后、左 / 右、上 / 下 |
| [ / ]、; / '、, / . | 横滚、俯仰、偏航 |
| TAB | 切换手：左 / 右 / 双手（镜像） |
| P | 回到初始姿态 |
| Z / X、C / V | 左 / 右夹爪 闭合 / 张开 |
| W / S、A / D | 底盘 前进 / 后退、转向（G1-D、R1-A7-D、H2-D） |
| R / F、空格 | 升降 上 / 下、底盘与升降停止（G1-D、R1-A7-D、H2-D） |
| T / G、Y / H | G1-D：腰 俯仰 / 偏航；R1-A7-D：头 俯仰 / 偏航；H2-D：腰 俯仰（T / G）、头 上 / 下（Y / H） |
| Q / E | R1-A7-D：腰 偏航；H2-D：头 偏航 |
| ESC | 退出 |

### 2.8 数据回放

```bash
python sim_main.py --device cpu --task Isaac-Stack-RgyBlock-G129-Dex1-Joint --enable_dex1_dds --robot_type g129 \
    --replay_data --file_path "/path/to/xr_teleoperate/teleop/utils/data"
```
- `--replay_data`：回放已录制的数据。
- `--file_path`：数据集目录（格式与 [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) 遥操作录制的数据一致）。

任务的离散奖励可以通过 `get_step_reward_value` 获取。

### 2.9 数据生成

在数据回放过程中修改光照和相机参数并重新采集图像，可以生成更多样的视觉数据用于数据增强，提高模型的泛化能力。

```bash
python sim_main.py --device cpu --task Isaac-Stack-RgyBlock-G129-Dex1-Joint --enable_dex1_dds --robot_type g129 \
    --replay_data --file_path "/path/to/xr_teleoperate/teleop/utils/data" --generate_data --generate_data_dir "./data2"
```
- `--generate_data`：生成新数据；`--generate_data_dir`：新数据保存目录。
- `--rerun_log`：生成数据时开启 rerun 日志。
- `--modify_light` / `--modify_camera`：修改光照 / 相机参数（需相应修改 `sim_main.py` 中的 `update_light` / `batch_augment_cameras_by_name`）。

大规模生成数据之前，请先仔细调试并测试这些参数。

## 3、任务场景搭建

### 3.1 代码结构

```
unitree_sim_isaaclab/
├── action_provider          [动作来源：DDS（G1/H1-2、Wholebody、G1-D、R1-A7-D、H2-D）、文件回放、策略]
├── dds                      [DDS 通信：机身、Dex1 / Dex3 / Inspire、G1-D / R1-A7-D / H2-D 底盘与升降、奖励、重置]
├── layeredcontrol           [底层控制：把动作设置到仿真环境中]
├── robots
│   ├── robot_assets.py      [从 USD 或 URDF 加载机器人（URDF 转 USD、连杆颜色、连杆 prim 路径）]
│   ├── unitree.py           [G1 / H1-2 配置]
│   ├── unitree_g1d.py       [G1-D 配置]
│   ├── unitree_r1a7d.py     [R1-A7-D 配置（Dex1 / Dex2-5）]
│   ├── unitree_h2d.py       [H2-D 配置（Dex1）]
│   ├── dex2_5_hand.py       [Dex2-5 腱绳手：关节、电机槽位、仿真传动模型]
│   ├── unitree_r17a.py      [R1-7A 机械臂机器人（Dex1 / Dex2-5 / O6）]
│   ├── r17a_urdf.py         [组合 R1-7A 机器人 URDF、手臂默认姿态]
│   ├── linkerhand_o6.py     [灵心 O6：关节、耦合关系、原始角度映射]
│   └── uniclib_calibration.json  [默认相机标定文件]
├── tasks
│   ├── common_config        [机器人 / 相机预设、相机标定读取、环境基础配置]
│   ├── common_event         [事件管理]
│   ├── common_observations  [机器人 / 手 / 夹爪 / 相机状态 -> DDS 与共享内存]
│   ├── common_rewards
│   ├── common_scene         [公共场景（除机器人以外的部分）]
│   ├── common_termination   [物体超出范围 / 重置条件]
│   ├── g1_tasks             [G1 任务]
│   ├── h1-2_tasks           [H1-2 任务]
│   ├── g1d_tasks            [G1-D 任务]
│   ├── r1a7d_tasks          [R1-A7-D 任务]
│   ├── h2d_tasks            [H2-D 任务]
│   ├── r17a_tasks           [R1-7A 机械臂任务]
│   └── utils
├── teleimager               [图像服务（ZMQ + WebRTC），git 子模块，sim 分支]
├── tools                    [键盘测试脚本、手臂逆解、数据转换、USD 工具]
├── launcher                 [仿真启动器：网页界面、DDS 进程（仿真域 1 / 真机域 0）、校准、MCP 服务]
├── launcher.py              [仿真启动器入口]
├── auto_setup_env.sh        [环境安装脚本]
├── fetch_assets.sh          [资源下载脚本]
└── sim_main.py              [主程序]
```

### 3.2 任务场景搭建步骤

使用已有的机器人配置搭建新任务时，按以下步骤操作：

#### 3.2.1 公共场景
参考已有文件，在 `tasks/common_scene` 中添加新任务的公共场景（除机器人以外的部分）。

#### 3.2.2 终止或物体重置条件
在 `tasks/common_termination` 中添加所需的判断条件。

#### 3.2.3 添加并注册任务
参考已有任务（如 `pick_place_cylinder_g1_29dof_dex1`），在 `tasks/<robot>_tasks/` 下新建任务目录：

- `mdp/observations.py`：导入需要的观测函数

```python
from tasks.common_observations.g1_29dof_state import get_robot_boy_joint_states
from tasks.common_observations.gripper_state import get_robot_gipper_joint_states
from tasks.common_observations.camera_state import get_camera_image

__all__ = ["get_robot_boy_joint_states", "get_robot_gipper_joint_states", "get_camera_image"]
```

- `mdp/terminations.py`：从 `common_termination` 导入判断条件

```python
from tasks.common_termination.base_termination_pick_place_cylinder import reset_object_estimate

__all__ = ["reset_object_estimate"]
```

- `__init__.py`：注册任务名

```python
import gymnasium as gym

from . import pickplace_cylinder_g1_29dof_dex1_joint_env_cfg

gym.register(
    id="Isaac-PickPlace-Cylinder-G129-Dex1-Joint",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={"env_cfg_entry_point": pickplace_cylinder_g1_29dof_dex1_joint_env_cfg.PickPlaceG129DEX1BaseFixEnvCfg},
    disable_env_checker=True,
)
```

- 环境配置文件（如 `pickplace_cylinder_g1_29dof_dex1_joint_env_cfg.py`）：导入公共场景、设置机器人位置并添加相机。配置类继承自 `tasks.common_config.env_configs.UnitreeManagerBasedRLEnvCfg`。注意 Isaac Lab 3.0 中四元数的顺序是 **(x, y, z, w)**。
- 在 `tasks/<robot>_tasks/__init__.py` 中导入新的任务模块。


### 📋 TODO List

- ⬜ 持续增加新的任务场景
- ⬜ 持续进行代码优化

## 🙏 鸣谢

该代码基于以下开源代码库构建。请访问以下链接查看各自的许可证：

1. https://github.com/isaac-sim/IsaacLab
2. https://github.com/isaac-sim/IsaacSim
3. https://github.com/zeromq/pyzmq
4. https://github.com/unitreerobotics/unitree_sdk2_python
