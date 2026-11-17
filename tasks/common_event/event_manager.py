# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0  
"""
event manager
"""
import torch
from isaaclab.managers import SceneEntityCfg
import isaaclab.envs.mdp as base_mdp
from isaaclab.managers import EventTermCfg


def reset_root_state_uniform(env, env_ids, pose_range, velocity_range, asset_cfg=SceneEntityCfg("robot")):
    """Reset an asset's root pose / velocity uniformly within the given ranges (Isaac Lab 3.0).

    In Isaac Lab 3.0 ``isaaclab.envs.mdp.reset_root_state_uniform`` is a ManagerTermBase class: the event manager
    builds it with ``(cfg, env)`` and then calls it. Calling the class like the former function passes the ranges to
    its constructor (``__init__() got an unexpected keyword argument 'pose_range'``). This builds the term once per
    environment, as the event manager does, and calls it.
    """
    term = getattr(env, "_unitree_root_reset_term", None)
    if term is None:
        cfg = EventTermCfg(func=base_mdp.reset_root_state_uniform, mode="reset",
                           params={"pose_range": {}, "velocity_range": {}})
        term = base_mdp.reset_root_state_uniform(cfg, env)
        env._unitree_root_reset_term = term
    return term(env, env_ids, pose_range=pose_range, velocity_range=velocity_range, asset_cfg=asset_cfg)


class SimpleEvent:
    def __init__(self, func, params=None):
        self.func = func
        self.params = params or {}

    def trigger(self, env):
        return self.func(env, **self.params)


class MultiObjectEvent:
    """支持多个物体操作的事件类"""
    
    def __init__(self, reset_configs=None):
        """
        Args:
            reset_configs: 多物体重置配置列表，格式为:
            [
                {
                    "asset_cfg": SceneEntityCfg("red_block"),
                    "pose_range": {"x": [-0.05, 0.05], "y": [-0.05, 0.05]},
                    "velocity_range": {}
                },
                {
                    "asset_cfg": SceneEntityCfg("yellow_block"),
                    "pose_range": {"x": [-0.03, 0.03], "y": [-0.03, 0.03]},
                    "velocity_range": {}
                }
            ]
        """
        self.reset_configs = reset_configs or []
    
    def trigger(self, env):
        """
        触发多物体重置事件
        """
        env_ids = torch.arange(env.num_envs, device=str(env.device))
        results = []
        
        for config in self.reset_configs:
            try:
                result = reset_root_state_uniform(
                    env=env,
                    env_ids=env_ids,
                    pose_range=config.get("pose_range", {}),
                    velocity_range=config.get("velocity_range", {}),
                    asset_cfg=config["asset_cfg"]
                )
                results.append(result)
                print(f"重置物体: {config['asset_cfg'].name}")
            except Exception as e:
                print(f"物体 {config['asset_cfg'].name} 重置失败: {e}")
        
        return results


class BatchObjectEvent:
    """批量物体事件类 - 更灵活的配置方式"""
    
    def __init__(self, object_names=None, pose_ranges=None, velocity_ranges=None):
        """
        Args:
            object_names: 物体名称列表，如 ["red_block", "yellow_block", "green_block"]
            pose_ranges: 位置范围配置，可以是:
                - 单个配置（所有物体使用相同范围）: {"x": [-0.05, 0.05], "y": [-0.05, 0.05]}
                - 字典配置（每个物体不同范围）: {"red_block": {...}, "yellow_block": {...}}
            velocity_ranges: 速度范围配置，格式同pose_ranges
        """
        self.object_names = object_names or []
        self.pose_ranges = pose_ranges or {}
        self.velocity_ranges = velocity_ranges or {}
    
    def trigger(self, env):
        """触发批量重置"""
        env_ids = torch.arange(env.num_envs, device=str(env.device))
        results = []
        
        for obj_name in self.object_names:
            try:
                # 获取该物体的pose_range配置
                if isinstance(self.pose_ranges, dict) and obj_name in self.pose_ranges:
                    pose_range = self.pose_ranges[obj_name]
                elif isinstance(self.pose_ranges, dict) and "x" in self.pose_ranges:
                    # 单个配置，所有物体使用相同配置
                    pose_range = self.pose_ranges
                else:
                    pose_range = {}
                
                # 获取该物体的velocity_range配置
                if isinstance(self.velocity_ranges, dict) and obj_name in self.velocity_ranges:
                    velocity_range = self.velocity_ranges[obj_name]
                elif isinstance(self.velocity_ranges, dict) and "linear" in self.velocity_ranges:
                    # 单个配置，所有物体使用相同配置
                    velocity_range = self.velocity_ranges
                else:
                    velocity_range = {}
                
                result = reset_root_state_uniform(
                    env=env,
                    env_ids=env_ids,
                    pose_range=pose_range,
                    velocity_range=velocity_range,
                    asset_cfg=SceneEntityCfg(obj_name)
                )
                results.append(result)
                print(f"✅ 重置物体: {obj_name}")
                
            except Exception as e:
                print(f"❌ 物体 {obj_name} 重置失败: {e}")
        
        return results


class SimpleEventManager:
    def __init__(self):
        self._events = {}

    def register(self, name, event):
        self._events[name] = event

    def trigger(self, name, env):
        event = self._events.get(name)
        if event:
            return event.trigger(env)
        else:
            print(f"Event {name} not registered")
    
    def register_multi_object_reset(self, name, object_names, pose_ranges=None, velocity_ranges=None):
        """
        便捷方法：注册多物体重置事件
        
        Args:
            name: 事件名称
            object_names: 物体名称列表
            pose_ranges: 位置范围配置
            velocity_ranges: 速度范围配置
        """
        event = BatchObjectEvent(
            object_names=object_names,
            pose_ranges=pose_ranges,
            velocity_ranges=velocity_ranges
        )
        self.register(name, event)