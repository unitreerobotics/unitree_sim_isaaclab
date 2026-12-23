# 命令行、DDS 与数据

[English](command_line.md) | 中文 · [返回 README](../README_zh-CN.md)

在终端直接运行 `sim_main.py`（[仿真启动器](../README_zh-CN.md#sim-launcher)会替你生成同样的命令）、各机器人的 DDS 接口、图像服务、键盘测试脚本、数据回放与数据生成。

## 1. 命令行启动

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
- `--task`：任务名称（在仿真启动器的任务列表中查看全部任务）。
- `--robot_type`：`g129` | `h1_2` | `g1d` | `r1a7d` | `r17a` | `h2d`，决定机身 DDS 与动作映射，需与任务中的机器人一致。
- `--enable_dex1_dds` / `--enable_dex3_dds` / `--enable_inspire_dds`：分别开启二指夹爪 / 三指灵巧手 / Inspire 手的 DDS（只能选一个）。
- `--enable_linkerhand_dds`：开启灵心 O6 手的 DDS（`rt/linkerhand/*`，R1-7A O6 任务）。
- `--enable_wholebody_dds`：开启移动控制指令（`Wholebody` 任务会自动开启）。
- `--camera_calib <文件>`：相机标定文件（见[第 2 节](#2-相机与图像服务)）。指定的文件不存在或不完整时，使用 `calib/` 中该机器人的默认文件（`$UNITREE_CAMERA_CALIB` 同样生效）。
- `--camera_include` / `--camera_exclude`：逗号分隔的相机名，开启 / 关闭对应相机（默认：头部双目 + 左右腕部相机）。
- `--no_render`：不启动 Sim 窗口并开启 WebRTC 视频流（Docker / 无显示器服务器上使用），可以用 [Isaac Sim WebRTC Streaming Client](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/manual_livestream_clients.html) 查看画面。
- `--device cpu`：物理仿真运行在 CPU 上（遥操作任务推荐）。
- `--render_fps`（默认 30）：相机和视窗的渲染频率（按仿真时间计），控制循环仍按 `--step_hz` 运行。调高画面更流畅，但仿真会变慢。
- `--physx_substeps`：细分物理步，不改变控制周期。G1-D、R1-A7-D 和 R1-7A 的 Dex1 任务在 CUDA 上默认把 `5 ms` 细分为两个 `2.5 ms` 子步；CPU 和其他任务默认不变。用 `--physx_substeps 1` 恢复原步长，或用 `--physics_dt` 显式指定步长。
- `--render_sync`：每次渲染都等待 GPU 完成（图像严格同步，但更慢）。默认不等待，图像最多晚一帧。
- `--image_server_in_process`：图像服务和仿真跑在同一进程（旧行为；默认在独立进程中运行）。
- `--view_camera`（`auto` | `world` | `follow` | `none`）：启动时视窗使用的相机。`world` 为固定的整体视角 `/World/PerspectiveCamera`；`follow` 为紧贴机器人头部后上方的跟随相机 `/World/FollowCamera`（跟随位置和朝向；机器人与相机之间有墙或物体时，相机会移到障碍物前方并抬高，从头顶往前看）；`auto` 时可移动机器人（G1-D、R1-A7-D、`Wholebody` 任务）用 `follow`，其余用 `world`。两个视角都可以随时在视窗的相机菜单里切换；它们是普通 USD 相机，不被查看时不产生渲染开销。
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

R1-A7-D 仿真固定使用中速档（mid：`rt/cmd_vel` 满量程 1.0 m/s）。

底盘和升降按真机辨识出的响应仿真（延迟、加减速限幅、滞后），参数见 `robots/sysid/`。

## 2. 相机与图像服务

仿真的相机图像通过图像服务 [teleimager](https://github.com/unitreerobotics/teleimager)（git 子模块 `teleimager/`，`sim` 分支；仿真配置 `teleimager_server_isaacsim.yaml` 随包提供，可用 `$TELEIMAGER_CONFIG` 覆盖）发布，接口与真机图像服务一致，[xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) 可直接连接（把 xr_teleoperate 中图像服务的 IP 改成运行仿真的机器 IP）。

| 相机 | ZMQ | WebRTC（https） |
|---|---|---|
| 头部（双目，左右拼接 1280×480） | 55555 | 60001 |
| 左腕 | 55556 | 60002 |
| 右腕 | 55557 | 60003 |

- 头部为双目相机。内参、畸变、双目外参以及腕部手眼位姿从标定文件读取（`--camera_calib`，格式见[相机内外参](camera_calibration_zh.md)）。标定文件中缺少的、或与仿真机器人不匹配的参数，会使用机器人 URDF / USD 中的相机安装位置。标定方法与文件格式见[相机内外参](camera_calibration_zh.md)。
- 如果图像服务的端口已被占用，启动时会直接报错退出。这些端口位于临时端口范围，可能被其他程序占用，可以预留：
  `sudo sysctl -w net.ipv4.ip_local_reserved_ports=55555-55557,55570,60000-60003`（写入 `/etc/sysctl.conf` 可永久生效）。
- WebRTC 页面使用 `~/.config/teleimager/` 中的自签名证书（`auto_setup_env.sh` 会生成；不存在时使用 `~/.config/xr_teleoperate/` 中的证书），首次访问需要在浏览器中信任该证书。

## 3. 键盘测试脚本

没有 XR 设备时，可以先启动仿真（[第 1 节](#1-命令行启动)或仿真启动器），再在同一环境的另一个终端运行：

```bash
python tools/g1_keyboard_teleop.py --hand dex1     # G1：手臂 + 手（dex1 / dex3 / inspire）
python tools/g1d_keyboard_teleop.py                # G1-D：底盘、升降柱、腰、手臂、夹爪
python tools/h2d_keyboard_teleop.py                  # H2-D：底盘、升降、腰俯仰、头、手臂、夹爪
python tools/r1a7d_keyboard_teleop.py                # R1-A7-D：底盘、升降柱、腰、头、手臂、Dex1 夹爪 / Dex2-5 手
python tools/r17a_keyboard_teleop.py                 # R1-7A：机械臂和 Dex1 / Dex2-5 / O6（按任务自动识别）
```

遥控脚本可以在仿真重启期间一直运行：收不到 `rt/lowstate` 时不发送任何指令；仿真（重新）启动后，先从新机器人的当前姿态同步目标再继续控制（`tools/teleop_sync.py`），不会把上一次会话的目标（例如转过的腰）带到新仿真里。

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

## 4. 数据回放

```bash
python sim_main.py --device cpu --task Isaac-Stack-RgyBlock-G129-Dex1-Joint --enable_dex1_dds --robot_type g129 \
    --replay_data --file_path "/path/to/xr_teleoperate/teleop/utils/data"
```
- `--replay_data`：回放已录制的数据。
- `--file_path`：数据集目录（格式与 [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) 遥操作录制的数据一致）。

任务的离散奖励可以通过 `get_step_reward_value` 获取。

## 5. 数据生成

在数据回放过程中修改光照和相机参数并重新采集图像，可以生成更多样的视觉数据用于数据增强，提高模型的泛化能力。

```bash
python sim_main.py --device cpu --task Isaac-Stack-RgyBlock-G129-Dex1-Joint --enable_dex1_dds --robot_type g129 \
    --replay_data --file_path "/path/to/xr_teleoperate/teleop/utils/data" --generate_data --generate_data_dir "./data2"
```
- `--generate_data`：生成新数据；`--generate_data_dir`：新数据保存目录。
- `--rerun_log`：生成数据时开启 rerun 日志。
- `--modify_light` / `--modify_camera`：修改光照 / 相机参数（需相应修改 `sim_main.py` 中的 `update_light` / `batch_augment_cameras_by_name`）。

大规模生成数据之前，请先仔细调试并测试这些参数。
