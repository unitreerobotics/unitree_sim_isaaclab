# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0

import gymnasium as gym

from . import stack_rgyblock_h2d_dex1_joint_env_cfg


gym.register(
    id="Isaac-Stack-RgyBlock-H2D-Dex1-Joint",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={
        "env_cfg_entry_point": stack_rgyblock_h2d_dex1_joint_env_cfg.StackRgyBlockH2DDEX1JointEnvCfg,
    },
    disable_env_checker=True,
)
