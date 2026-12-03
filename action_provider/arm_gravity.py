# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Gravity load of the arm (and waist yaw) joints of the wheeled robots (G1-D, R1-A7-D, H2-D).

The simulated base is carried kinematically (its velocity is written every control step, action_provider_g1d_dds.py),
which would cancel gravity on the joints only partly (the robot falls freely between two writes, the wheels touch the
floor now and then), so the robots are simulated WITHOUT physical gravity (robots/unitree_*.py disable_gravity) and
the joint torque gravity causes with the base held still, -g(q) (Pinocchio, the robot's URDF with its base fixed,
gravity in the base frame), is added to the motors' joints as an effort: the arms carry exactly the model's weight,
like on the real robot (with the real motor gains, kp 30 .. 300, gravity compensation as tau). The published joint
torque (rt/lowstate tau_est) is the motor torque without it (``robot._sim_extra_joint_effort``).
"""

from __future__ import annotations

import numpy as np
import torch


class ArmGravity:
    def __init__(self, robot, joint_ids: torch.Tensor, name: str = "arm_gravity"):
        import pinocchio as pin

        path = getattr(robot.cfg.spawn, "asset_path", None)
        if not path or not str(path).lower().endswith(".urdf"):
            raise ValueError(f"needs the robot's URDF (spawn is {type(robot.cfg.spawn).__name__})")
        self._pin = pin
        self.model = pin.buildModelFromUrdf(path)  # base fixed at the root link
        self.data = self.model.createData()
        names = list(robot.data.joint_names)
        m = self.model
        self._q_map = []  # (sim joint index, pinocchio q index, nq)
        for j in range(1, m.njoints):
            n = m.names[j]
            if n in names and m.nqs[j] in (1, 2):
                self._q_map.append((names.index(n), m.idx_qs[j], m.nqs[j]))
        self._v_idx = []
        for i in joint_ids.tolist():
            n = names[i]
            if not m.existJointName(n):
                raise ValueError(f"joint {n} not in {path}")
            self._v_idx.append(m.idx_vs[m.getJointId(n)])
        self.robot, self.joint_ids, self.name = robot, joint_ids, name

    def torque(self) -> torch.Tensor:
        """g(q) at the joints: the torque that holds them against gravity [N·m] (same order as joint_ids)."""
        pin, m = self._pin, self.model
        data = self.robot.data
        jq = data.joint_pos.torch[0].detach().cpu().numpy().astype(np.float64)
        q = pin.neutral(m)
        for si, qi, nq in self._q_map:
            if nq == 1:
                q[qi] = jq[si]
            else:  # continuous joint: (cos, sin)
                q[qi], q[qi + 1] = np.cos(jq[si]), np.sin(jq[si])
        x, y, z, w = (float(c) for c in data.root_link_pose_w.torch[0, 3:7])  # xyzw
        r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        m.gravity.linear = r.T @ np.array([0.0, 0.0, -9.81])  # gravity in the base frame
        g = pin.computeGeneralizedGravity(m, self.data, q)
        return torch.tensor(g[self._v_idx], dtype=torch.float32, device=self.joint_ids.device)
