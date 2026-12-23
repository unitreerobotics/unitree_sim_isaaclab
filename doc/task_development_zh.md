# 任务开发

[English](task_development.md) | 中文 · [返回 README](../README_zh-CN.md)

项目代码结构，以及手动添加新任务的步骤。不写代码、从场景 USD 创建任务请用仿真启动器的[创建任务](launcher/create_task_zh.md)。

Dex1 双指由一个电机驱动。新任务应复用 `robots/robot_assets.py` 的 `couple_dex1_jaws=True` 和 `dex1_actuator()`：在物理层约束两指行程相等，只驱动第一指。两指的运动轴方向相反，耦合系数仍为 `+1`。保留两指关节名及 DDS 开口反馈；DDS 力矩估计不是指垫接触力。


## 1. 代码结构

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
│   └── （默认相机标定文件在仓库的 calib/ 目录，按机器人系列区分）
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

## 2. 任务场景搭建步骤

使用已有的机器人配置搭建新任务时，按以下步骤操作：

### 2.1 公共场景
参考已有文件，在 `tasks/common_scene` 中添加新任务的公共场景（除机器人以外的部分）。

### 2.2 终止或物体重置条件
在 `tasks/common_termination` 中添加所需的判断条件。

### 2.3 添加并注册任务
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
