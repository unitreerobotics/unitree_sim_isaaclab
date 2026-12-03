# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Empty calibration environments (env_cfg.py), started from the launcher's calibration page; hidden from its task list
("hidden" in the metadata). One literal gym.register per task: the launcher's static scan reads the ids from the source."""

import gymnasium as gym

from . import env_cfg


gym.register(
    id="Isaac-Calib-Empty-G1D-Dex1-Joint",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={"env_cfg_entry_point": env_cfg.CalibG1DDex1EnvCfg,
            "unitree": {"robot_type": "g1d", "end_effector": "dex1", "hidden": True, "calib": True, "scene_label": "校准空场景"}},
    disable_env_checker=True,
)

gym.register(
    id="Isaac-Calib-Empty-G1D-Dex3-Joint",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={"env_cfg_entry_point": env_cfg.CalibG1DDex3EnvCfg,
            "unitree": {"robot_type": "g1d", "end_effector": "dex3", "hidden": True, "calib": True, "scene_label": "校准空场景"}},
    disable_env_checker=True,
)

gym.register(
    id="Isaac-Calib-Empty-R1A7D-Dex1-Joint",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={"env_cfg_entry_point": env_cfg.CalibR1A7DDex1EnvCfg,
            "unitree": {"robot_type": "r1a7d", "end_effector": "dex1", "hidden": True, "calib": True, "scene_label": "校准空场景"}},
    disable_env_checker=True,
)

gym.register(
    id="Isaac-Calib-Empty-R1A7D-Dex2_5-Joint",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={"env_cfg_entry_point": env_cfg.CalibR1A7DDex25EnvCfg,
            "unitree": {"robot_type": "r1a7d", "end_effector": "dex2_5", "hidden": True, "calib": True, "scene_label": "校准空场景"}},
    disable_env_checker=True,
)

gym.register(
    id="Isaac-Calib-Empty-H2D-Dex1-Joint",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={"env_cfg_entry_point": env_cfg.CalibH2DDex1EnvCfg,
            "unitree": {"robot_type": "h2d", "end_effector": "dex1", "hidden": True, "calib": True, "scene_label": "校准空场景"}},
    disable_env_checker=True,
)
