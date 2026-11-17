# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Action override of the simulation API (sim_api/, ``sim_main.py --sim_api``).

Wraps the running action provider (DDS, ...). Every step the wrapped provider still computes its action (so its side
effects - mobile base response, state publishing, gripper mapping - stay as they are); joints with an API override
take the API value instead. Overrides are joint position targets in rad, converted to the raw action of the
``joint_pos`` term (``(q - offset) / scale``, the term uses the default joint positions as offset); the controller
then clamps them to the joint limits as for every action.
"""

from __future__ import annotations

from typing import Dict, Optional

import torch

from action_provider.action_base import ActionProvider


class ApiActionOverride(ActionProvider):
    def __init__(self, base: ActionProvider, env):
        super().__init__("ApiActionOverride")
        self.base = base
        self.env = env
        term = env.action_manager.get_term("joint_pos")
        robot = env.scene["robot"]
        ids = term._joint_ids
        names = list(robot.data.joint_names)
        self.joint_names = names if isinstance(ids, slice) else [names[i] for i in ids.tolist()]
        self._index = {n: i for i, n in enumerate(self.joint_names)}
        self._offset = torch.as_tensor(term._offset, device=str(env.device)).reshape(-1, len(self.joint_names))[0].float()
        scale = torch.as_tensor(term._scale, device=str(env.device)).float()
        self._scale = scale.expand(len(self.joint_names)) if scale.numel() == 1 else scale.reshape(-1)[: len(self.joint_names)]
        self._override: Dict[int, float] = {}  # action index -> joint target [rad]

    # ------------------------------------------------------------------ override
    def set_targets(self, targets: Dict[str, float]):
        """Joint targets [rad] by joint name (validated by the caller); they stay until clear()."""
        for name, q in targets.items():
            self._override[self._index[name]] = float(q)

    def clear(self):
        self._override.clear()

    @property
    def overridden(self) -> Dict[str, float]:
        return {self.joint_names[i]: q for i, q in self._override.items()}

    # ------------------------------------------------------------------ ActionProvider
    def get_action(self, env) -> Optional[torch.Tensor]:
        action = self.base.get_action(env)
        if not self._override:
            return action
        if action is None:  # provider has nothing new: start from the last applied action
            action = env.action_manager.action.clone()
        action = action.clone()
        idx = torch.tensor(list(self._override), device=action.device, dtype=torch.long)
        q = torch.tensor(list(self._override.values()), device=action.device, dtype=action.dtype)
        action[0, idx] = (q - self._offset[idx]) / self._scale[idx]
        return action

    def start(self):
        self.base.start()

    def stop(self):
        self.base.stop()

    def cleanup(self):
        self.base.cleanup()

    def __getattr__(self, item):  # e.g. replay helpers of the wrapped provider
        base = self.__dict__.get("base")
        if base is None:
            raise AttributeError(item)
        return getattr(base, item)
