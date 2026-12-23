# Task development

English | [中文](task_development_zh.md) · [Back to README](../README.md)

Code structure of the project and the steps to add a new task by hand. To create a task from a scene USD without writing code, use [Create task](launcher/create_task.md) of the Sim Launcher.


The Dex1 has one motor for both jaws. New tasks should reuse `couple_dex1_jaws=True` and `dex1_actuator()` from `robots/robot_assets.py`: the physics solver enforces equal jaw travel and only the first jaw is driven. The jaw axes point in opposite directions, so the coupling coefficient is `+1`. Both joint names and the DDS opening feedback are preserved; DDS effort estimates are not pad contact forces.

## 1. Code structure

```
unitree_sim_isaaclab/
├── action_provider          [action sources: DDS (G1/H1-2, Wholebody, G1-D, R1-A7-D, H2-D), file replay, policy]
├── dds                      [DDS communication: robot body, Dex1 / Dex3 / Inspire, G1-D / R1-A7-D / H2-D base & lift, rewards, reset]
├── layeredcontrol           [low-level control: applies actions to the environment]
├── robots
│   ├── robot_assets.py      [load robots from USD or URDF (URDF -> USD conversion, link colors, link prim paths)]
│   ├── unitree.py           [G1 / H1-2 configurations]
│   ├── unitree_g1d.py       [G1-D configuration]
│   ├── unitree_r1a7d.py     [R1-A7-D configuration (Dex1 / Dex2-5)]
│   ├── unitree_h2d.py       [H2-D configuration (Dex1)]
│   ├── dex2_5_hand.py       [Dex2-5 tendon hand: joints, motor slots, simulated transmission]
│   ├── unitree_r17a.py      [R1-7A arm robots (Dex1 / Dex2-5 / O6)]
│   ├── r17a_urdf.py         [assembles the R1-7A robot URDFs, arm poses]
│   ├── linkerhand_o6.py     [LinkerHand O6: joints, couplings, raw angle mapping]
│   └── (default camera calibrations are in the repository's calib/ folder, one per robot family)
├── tasks
│   ├── common_config        [robot / camera presets, camera calibration loading, environment base config]
│   ├── common_event         [event management]
│   ├── common_observations  [robot / hand / gripper / camera state -> DDS & shared memory]
│   ├── common_rewards
│   ├── common_scene         [shared scenes (everything except the robot)]
│   ├── common_termination   [object out of range / reset conditions]
│   ├── g1_tasks             [G1 tasks]
│   ├── h1-2_tasks           [H1-2 tasks]
│   ├── g1d_tasks            [G1-D tasks]
│   ├── r1a7d_tasks          [R1-A7-D tasks]
│   ├── h2d_tasks            [H2-D tasks]
│   ├── r17a_tasks           [R1-7A arm tasks]
│   └── utils
├── teleimager               [image server (ZMQ + WebRTC), git submodule, branch sim]
├── tools                    [keyboard test scripts, arm IK, data conversion, USD tools]
├── launcher                 [Sim Launcher: web UI, DDS worker (sim domain 1 / real domain 0), calibration, MCP server]
├── launcher.py              [Sim Launcher entry point]
├── auto_setup_env.sh        [environment setup]
├── fetch_assets.sh          [asset download]
└── sim_main.py              [entry point]
```

## 2. Steps to build a new task

To build a new task with an existing robot configuration:

### 2.1 Common scene
Add the scene (everything except the robot) in `tasks/common_scene`, following the existing files.

### 2.2 Termination / reset conditions
Add the conditions in `tasks/common_termination`.

### 2.3 Add and register the task
Create a task directory below `tasks/<robot>_tasks/`, following an existing task, e.g. `pick_place_cylinder_g1_29dof_dex1`:

- `mdp/observations.py`: import the observation functions you need

```python
from tasks.common_observations.g1_29dof_state import get_robot_boy_joint_states
from tasks.common_observations.gripper_state import get_robot_gipper_joint_states
from tasks.common_observations.camera_state import get_camera_image

__all__ = ["get_robot_boy_joint_states", "get_robot_gipper_joint_states", "get_camera_image"]
```

- `mdp/terminations.py`: import the conditions from `common_termination`

```python
from tasks.common_termination.base_termination_pick_place_cylinder import reset_object_estimate

__all__ = ["reset_object_estimate"]
```

- `__init__.py`: register the task name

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

- The environment configuration (e.g. `pickplace_cylinder_g1_29dof_dex1_joint_env_cfg.py`): import the common scene, set the robot pose and add the cameras. Derive it from `tasks.common_config.env_configs.UnitreeManagerBasedRLEnvCfg`. With Isaac Lab 3.0, quaternions are written in **(x, y, z, w)** order.
- Import the new task module in `tasks/<robot>_tasks/__init__.py`.
