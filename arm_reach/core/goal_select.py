"""Damped-least-squares IK of the torso -> TCP chain (7 arm joints, torso frame, analytic Jacobian), self clearance and
the comfort refinement - OFFLINE ONLY: tools/ik_net.py uses them to generate the config-net training data. Nothing here
runs in training environments or on the robot (no IK in inference; the IK goal hint and the half-turn goal symmetry
selection that lived here were removed on 2026-11-24, docs/history.md)."""
from __future__ import annotations

import torch

from .arm_geometry import DEX1_TOOL_POS, FLANGE_LINK, FRAME_LINK, TCP_LINK, G1DArmModel
from .kinematics import axis_angle_to_matrix, rotation_error

HALF_TURN = (1.0, -1.0, -1.0)  # R @ diag(1,-1,-1) = R * Rx(pi)


class TcpChain:
    """Torso -> flange -> tool forward kinematics of the 7 arm joints with the analytic Jacobian (torso frame).
    The tool frame (pos [N,3], rot [N,3,3] in the flange frame) defaults to the Dex1 TCP."""

    def __init__(self, model: G1DArmModel):
        kin = model.kin
        flange = getattr(model, "flange_link", FLANGE_LINK)
        links = kin.chain(flange)
        links = links[links.index(FRAME_LINK):]
        dev = model.arm_limits.device
        self.steps = []  # (origin_rot, origin_pos, axis, arm index or -1)
        arm_names = [kin.joint_names[i] for i in model.arm_joint_idx.tolist()]
        for child in links[1:]:
            j = kin._joint_of_child[child]
            idx = arm_names.index(j.name) if j.name in arm_names else -1
            if j.type in ("revolute", "continuous") and idx < 0:
                raise ValueError(f"joint {j.name} between {FRAME_LINK} and {flange} is not an arm joint")
            self.steps.append((j.origin_rot.to(dev, torch.float32), j.origin_pos.to(dev, torch.float32),
                               j.axis.to(dev, torch.float32), idx))
        if flange == FLANGE_LINK and getattr(model, "tcp_link", None) in (None, TCP_LINK):
            self.tool_pos = torch.tensor(DEX1_TOOL_POS, device=dev, dtype=torch.float32)
        else:  # another arm (bimanual): the model's TCP in its flange frame, from the URDF at q = 0
            from .kinematics import relative_pose

            q0 = torch.zeros(1, len(kin.joint_names), dtype=torch.float64)
            ps = kin.forward(q0, [flange, model.tcp_link])
            p_, r_ = relative_pose(*ps[flange], *ps[model.tcp_link])
            off = model.tcp_offset.double().cpu()
            self.tool_pos = (p_[0] + r_[0] @ off).to(dev, torch.float32)

    def forward(self, q: torch.Tensor, jacobian: bool = False, tool=None):
        """q [N,7] -> tool pos [N,3], rot [N,3,3] (torso frame) and, optionally, J [N,6,7] (linear; angular)."""
        n = q.shape[0]
        rot = torch.eye(3, device=q.device).expand(n, 3, 3)
        pos = torch.zeros(n, 3, device=q.device)
        axes, origins = [], []
        for o_rot, o_pos, axis, idx in self.steps:
            pos = pos + (rot @ o_pos)
            rot = rot @ o_rot
            if idx >= 0:
                axes.append(rot @ axis)
                origins.append(pos)
                rot = rot @ axis_angle_to_matrix(axis, q[:, idx])
        if tool is None:
            tcp = pos + rot @ self.tool_pos
        else:
            tcp = pos + (rot @ tool[0][..., None])[..., 0]
            rot = rot @ tool[1]
        if not jacobian:
            return tcp, rot
        z = torch.stack(axes, dim=-1)  # [N,3,7] (arm joints in chain order == arm index order)
        p = torch.stack(origins, dim=-1)
        jv = torch.linalg.cross(z, tcp[..., None] - p, dim=1)
        return tcp, rot, torch.cat((jv, z), dim=1)


def dls_ik(chain: TcpChain, q0: torch.Tensor, p_goal: torch.Tensor, r_goal: torch.Tensor, lo: torch.Tensor,
           hi: torch.Tensor, iters: int = 30, damping: float = 0.05, rot_weight: float = 0.3,
           max_step: float = 0.3, tool=None):
    """Batched damped-least-squares IK of the TCP pose (torso frame), joints clamped to [lo, hi].
    Returns q [N,7], position error [N], rotation error [N]."""
    q = q0.clone()
    w = torch.tensor([1.0, 1.0, 1.0, rot_weight, rot_weight, rot_weight], device=q.device)
    eye = torch.eye(6, device=q.device)
    for _ in range(iters):
        p, r, jac = chain.forward(q, jacobian=True, tool=tool)
        e = torch.cat((p_goal - p, rotation_error(r_goal, r)), dim=-1) * w
        jw = jac * w[None, :, None]
        dq = (jw.transpose(1, 2) @ torch.linalg.solve(jw @ jw.transpose(1, 2) + damping**2 * eye, e[..., None]))[..., 0]
        dq = dq * (max_step / dq.abs().amax(-1, keepdim=True).clamp_min(max_step))
        q = torch.minimum(torch.maximum(q + dq, lo), hi)
    p, r = chain.forward(q, tool=tool)
    return q, (p_goal - p).norm(dim=-1), rotation_error(r_goal, r).norm(dim=-1)


def self_clearance(model: G1DArmModel, q: torch.Tensor, base_q: dict) -> torch.Tensor:
    """Min self clearance [N] of arm configurations q [N,7] (base_q values [N])."""
    n, dev = q.shape[0], q.device
    g = model.forward(model.full_q(q, base_q))
    _, _, sc = model.clearances(g, torch.zeros(n, 1, 3, device=dev),
                                torch.tensor([0.0, 0, 0, 1], device=dev).expand(n, 1, 4),
                                torch.ones(n, 1, 3, device=dev), torch.zeros(n, 1, dtype=torch.bool, device=dev))
    return sc.min(dim=-1).values


_CHAINS: dict = {}


def get_chain(model: G1DArmModel) -> TcpChain:
    if id(model) not in _CHAINS:
        _CHAINS[id(model)] = TcpChain(model)
    return _CHAINS[id(model)]


HINT_SEEDS = (
    (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    (-0.6, -0.3, 0.0, 1.2, 0.0, 0.0, 0.0),
    (-1.2, -0.2, 0.3, 1.0, 0.0, 0.0, 0.0),
    (0.3, -0.5, 0.0, 1.5, 0.0, 0.0, 0.0),
)


def comfort_refine(chain: TcpChain, q: torch.Tensor, p_goal: torch.Tensor, r_goal: torch.Tensor, limits: torch.Tensor,
                   lo: torch.Tensor, hi: torch.Tensor, iters: int = 80, tau: float = 0.10, step: float = 0.04,
                   damping: float = 0.03, tool=None):
    """Self-motion of a 7-DOF solution that moves every joint away from its limits (OFFLINE: training data of the
    goal-configuration predictor, analysis). The TCP pose stays at the goal: each iteration is a damped-least-squares
    pose correction plus a step in the Jacobian's null space along -grad H, H(q) = sum_j exp(-d_j / tau), d_j =
    distance of joint j to its nearer URDF limit (``limits`` [7,2]) - a soft "maximize the smallest limit distance":
    the shoulder / elbow take over what a wrist joint at its limit was doing. q [N,7] = IK solutions of the pose,
    clamped to [lo, hi] throughout. Returns (q [N,7], position error [N], rotation error [N])."""
    q = q.clone()
    eye6 = torch.eye(6, device=q.device)
    eye7 = torch.eye(7, device=q.device)
    for k in range(iters):
        p, r, jac = chain.forward(q, jacobian=True, tool=tool)
        e = torch.cat((p_goal - p, rotation_error(r_goal, r)), dim=-1)
        jjt = jac @ jac.transpose(1, 2) + damping**2 * eye6
        jpinv = jac.transpose(1, 2) @ torch.linalg.inv(jjt)  # [N,7,6]
        dq_task = (jpinv @ e[..., None])[..., 0]
        d_lo, d_hi = q - limits[:, 0], limits[:, 1] - q
        near_lo = d_lo < d_hi
        d = torch.where(near_lo, d_lo, d_hi)
        grad = -torch.exp(-d / tau) / tau * torch.where(near_lo, 1.0, -1.0)  # dH/dq
        null = eye7 - jpinv @ jac
        dq_null = -(null @ grad[..., None])[..., 0]
        nrm = dq_null.norm(dim=-1, keepdim=True).clamp_min(1e-9)
        s = step if k < iters - 10 else 0.0  # the last iterations only restore the pose
        dq_null = dq_null / nrm * torch.minimum(nrm * 0.02, torch.full_like(nrm, s))
        q = torch.minimum(torch.maximum(q + dq_task + dq_null, lo), hi)
    p, r = chain.forward(q, tool=tool)
    return q, (p_goal - p).norm(dim=-1), rotation_error(r_goal, r).norm(dim=-1)
