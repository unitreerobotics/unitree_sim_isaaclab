# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Robot presets for the Unitree H2-D (independent of the G1 / G1-D presets)."""

from typing import Dict, Optional, Tuple

from isaaclab.assets import ArticulationCfg
from isaaclab.utils import configclass

from robots.unitree_h2d import H2D_BASE_HEIGHT, H2D_CFG_WITH_DEX1


@configclass
class H2DRobotPresets:
    """H2-D (wheeled base + lift + waist pitch + head + two 7-DoF arms) presets.

    The default pose faces +y; the shoulders are at the height of the G1-D shoulders at lift 0 (lift height 0.15 m). The base, lift and
    waist pitch are driven from DDS by action_provider/action_provider_h2d_dds.py. Move the robot with ``init_pos``
    (it faces +y: a smaller y is further away from the table).
    """

    @classmethod
    def h2_d_dex1(
        cls,
        init_pos: Tuple[float, float, float] = (-0.15, -0.2043, H2D_BASE_HEIGHT),
        init_rot: Tuple[float, float, float, float] = (0, 0, 0.7071, 0.7071),
        custom_joint_pos: Optional[Dict[str, float]] = None,
        prim_path: str = "/World/envs/env_.*/Robot",
    ) -> ArticulationCfg:
        """H2-D with Dex1 grippers. ``custom_joint_pos`` overrides defaults, e.g. {"waist_heave_joint": -0.45} (lift lowest)."""
        base = H2D_CFG_WITH_DEX1
        joint_pos = {**base.init_state.joint_pos, **(custom_joint_pos or {})}
        return base.replace(
            prim_path=prim_path,
            init_state=ArticulationCfg.InitialStateCfg(pos=init_pos, rot=init_rot, joint_pos=joint_pos, joint_vel={".*": 0.0}),
        )
