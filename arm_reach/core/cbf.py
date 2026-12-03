"""Control-barrier-function projection of the arm velocity command (pure torch, shared by training and deploy).

For every collision sphere s with obstacle clearance d_s, normal n_s (outward from the closest box) and position
Jacobian J_s (d p_s / d q_arm), the barrier h_s = d_s - margin must satisfy

        dh_s/dt = n_s^T J_s q_dot  >=  -alpha * h_s

The commanded joint velocity is corrected by sequential closed-form projections onto the most violated
half-spaces (minimal change in joint space). Spheres far from every obstacle (d_s > active_dist) are ignored.
CBF-RL (arXiv 2510.14959): train with the filter in the loop plus a reward for not needing it; deploy with or without.
"""
from __future__ import annotations

import torch

from .arm_geometry import G1DArmModel


def sphere_jacobian(model: G1DArmModel, q_full: torch.Tensor, eps: float = 1e-3) -> torch.Tensor:
    """Finite-difference Jacobian of all sphere centers w.r.t. the 7 arm joints: [N,S,3,7] (torso frame)."""
    n, j = q_full.shape
    idx = model.arm_joint_idx
    qs = q_full[:, None].repeat(1, 8, 1)  # [N,8,J]: unperturbed + 7 perturbed
    ar = torch.arange(7, device=q_full.device)
    qs[:, 1 + ar, idx] += eps
    g = model.forward(qs.reshape(n * 8, j))
    c = g.sphere_centers.reshape(n, 8, -1, 3)
    return ((c[:, 1:] - c[:, :1]) / eps).permute(0, 2, 3, 1)  # [N,S,3,7]


def cbf_project(qdot: torch.Tensor, jac: torch.Tensor, clear: torch.Tensor, normal: torch.Tensor,
                margin: float = 0.03, alpha: float = 4.0, active_dist: float = 0.15, iters: int = 3,
                max_push: float = 0.05) -> torch.Tensor:
    """Project the joint-velocity command [N,7] (rad/s) onto the CBF constraints. Returns the safe command.

    Inside the margin (h < 0) the required outward speed alpha*|h| is capped at ``max_push`` [m/s], so a box that
    (wrongly, e.g. perception bias) already overlaps the arm pushes it out gently instead of with a jump.
    """
    c = (normal[..., None, :] @ jac)[..., 0, :]  # [N,S,7]  n^T J
    h = clear - margin  # [N,S]
    h = torch.maximum(h, torch.full_like(h, -max_push / alpha))
    active = clear < active_dist
    cn2 = c.square().sum(-1).clamp_min(1e-6)
    q = qdot
    for _ in range(iters):
        viol = -((c * q[:, None]).sum(-1) + alpha * h)  # > 0: constraint violated
        viol = torch.where(active, viol, torch.full_like(viol, -1.0))
        worst, k = viol.max(dim=1)  # most violated sphere per env
        ck = torch.gather(c, 1, k[:, None, None].expand(-1, 1, 7))[:, 0]
        step = torch.clamp(worst, min=0.0) / torch.gather(cn2, 1, k[:, None])[:, 0]
        q = q + step[:, None] * ck
    return q


def cbf_project_box(qdot: torch.Tensor, jac: torch.Tensor, clear: torch.Tensor, normal: torch.Tensor,
                    lb: torch.Tensor, ub: torch.Tensor, margin: float = 0.0, alpha: float = 4.0,
                    active_dist: float = 0.15, iters: int = 6, max_push: float = 0.05) -> torch.Tensor:
    """cbf_project with per-joint velocity bounds lb <= q_dot <= ub [N,7] (rad/s): the speed limit and the joint
    limits (a joint at its limit cannot move further out, lb or ub = 0 there).

    cbf_project corrects along n^T J with every joint; the caller then clamps the result to the speed limit and the
    command filter stops joints at their limits, so the part of the correction that was put on a saturated joint is
    lost and the constraint is violated again (2026-11-13, bimanual safety diagnosis: 37 of 48 collisions of a
    scripted controller had a joint at its limit and a constraint that was satisfied before and violated after the
    clamp). Here every projection step only uses the joints that can still move in the required direction, and the
    result is inside the bounds by construction."""
    c = (normal[..., None, :] @ jac)[..., 0, :]  # [N,S,7]
    h = clear - margin
    h = torch.maximum(h, torch.full_like(h, -max_push / alpha))
    active = clear < active_dist
    q = torch.minimum(torch.maximum(qdot, lb), ub)
    for _ in range(iters):
        viol = -((c * q[:, None]).sum(-1) + alpha * h)
        viol = torch.where(active, viol, torch.full_like(viol, -1.0))
        worst, k = viol.max(dim=1)
        ck = torch.gather(c, 1, k[:, None, None].expand(-1, 1, 7))[:, 0]
        free = ~(((q >= ub - 1e-6) & (ck > 0)) | ((q <= lb + 1e-6) & (ck < 0)))
        ck = ck * free
        step = torch.clamp(worst, min=0.0) / ck.square().sum(-1).clamp_min(1e-6)
        q = torch.minimum(torch.maximum(q + step[:, None] * ck, lb), ub)
    return q
