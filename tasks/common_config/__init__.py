"""
公共配置模块
提供可复用的机器人和相机配置
"""

from .robot_configs import RobotBaseCfg, H12RobotPresets, RobotJointTemplates,G1RobotPresets
from .g1d_robot_configs import G1DRobotPresets
from .r1a7d_robot_configs import R1A7DRobotPresets
from .h2d_robot_configs import H2DRobotPresets
from .camera_configs import CameraBaseCfg, CameraPresets
from .env_configs import UnitreeManagerBasedRLEnvCfg

__all__ = [
    "RobotBaseCfg",
    "G1RobotPresets",
    "G1DRobotPresets",
    "R1A7DRobotPresets",
    "H2DRobotPresets",
    "H12RobotPresets",
    "RobotJointTemplates",
    "CameraBaseCfg",
    "CameraPresets",
    "UnitreeManagerBasedRLEnvCfg",
]
