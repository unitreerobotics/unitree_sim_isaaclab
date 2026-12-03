"""Gravity feed-forward torque of the arm (pure torch, shared by training and deployment).

Real G1-D motors run tau = kp (q* - q) + kd (dq* - dq) + tau_ff. Without tau_ff the arm sags by tau_gravity / kp:
with a 1-2 kg payload that alone costs ~2-3 mm at the TCP (evaluation 2026-11-13), which the policy has to
compensate blindly because the payload is not observed. With tau_ff = the static holding torque of the arm links +
the (estimated) payload, the PD only has to correct the residual.

Holding torque  tau_j = dV / dq_j,  V = sum_i m_i g z_i  (world z up = URDF root z; the base is upright),
computed by finite differences of the link COM heights for the 7 arm joints (8 FK evaluations per row).
Links: every link below the first arm joint (arm, end-effector base, fingers) with its URDF inertial, plus a point
payload at the TCP.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET

import torch

from .arm_geometry import RIGHT_ARM_JOINTS, TCP_LINK, TCP_OFFSET, G1DArmModel

GRAVITY = 9.81


class ArmGravity:
    def __init__(self, model: G1DArmModel, urdf_path: str):
        self.model = model
        kin = model.kin
        first = next(j for j in kin._joints if j.name == getattr(model, "arm_joints", RIGHT_ARM_JOINTS)[0])
        root_link = first.child
        self.links = [l for l in kin.links if root_link in kin.chain(l)]
        inert = {}
        for ln in ET.parse(urdf_path).getroot().findall("link"):
            m = ln.find("inertial/mass")
            if m is None:
                continue
            o = ln.find("inertial/origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            inert[ln.get("name")] = (float(m.get("value")), xyz)
        self.links = [l for l in self.links if l in inert and inert[l][0] > 0]
        dev = model.device
        self.mass = torch.tensor([inert[l][0] for l in self.links], device=dev)
        self.com = torch.tensor([inert[l][1] for l in self.links], device=dev)
        self.tcp_link = getattr(model, "tcp_link", TCP_LINK)  # bimanual: the left model has its own
        self.fk_links = list(dict.fromkeys(self.links + [self.tcp_link]))
        self.tcp_off = model.tcp_offset.to(dev) if hasattr(model, "tcp_offset") else torch.tensor(TCP_OFFSET, device=dev)
        self.total_mass = float(self.mass.sum())

    def _potential(self, q_full: torch.Tensor, payload: torch.Tensor, mass_scale: torch.Tensor) -> torch.Tensor:
        poses = self.model.kin.forward(q_full, self.fk_links)
        z = torch.stack([poses[l][0][:, 2] + (poses[l][1][:, 2, :] * self.com[i]).sum(-1)
                         for i, l in enumerate(self.links)], dim=1)  # [M, L] COM heights
        v = (z * self.mass).sum(-1) * mass_scale
        tp, tr = poses[self.tcp_link]
        v = v + payload * (tp[:, 2] + (tr[:, 2, :] * self.tcp_off).sum(-1))
        return v * GRAVITY

    def holding_torque(self, q_full: torch.Tensor, payload: torch.Tensor | None = None,
                       mass_scale: torch.Tensor | float = 1.0, eps: float = 1e-3) -> torch.Tensor:
        """q_full [N, J] (model joint order), payload [N] kg (point mass at the TCP). Returns [N, 7] N m."""
        n, j = q_full.shape
        dev = q_full.device
        if payload is None:
            payload = torch.zeros(n, device=dev)
        if not torch.is_tensor(mass_scale):
            mass_scale = torch.full((n,), float(mass_scale), device=dev)
        idx = self.model.arm_joint_idx
        qs = q_full[:, None].repeat(1, 8, 1)
        ar = torch.arange(7, device=dev)
        qs[:, 1 + ar, idx] += eps
        v = self._potential(qs.reshape(n * 8, j), payload.repeat_interleave(8), mass_scale.repeat_interleave(8))
        v = v.reshape(n, 8)
        return (v[:, 1:] - v[:, :1]) / eps
