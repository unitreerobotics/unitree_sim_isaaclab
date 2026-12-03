"""Jerk-limited joint command filter (pure torch, no framework dependency).

Used identically in training (as the action term) and on the robot, so the commanded trajectory the policy was
trained with is reproduced exactly. All quantities are per control step; callers convert from rad/s, rad/s^2,
rad/s^3 by multiplying with the step time.

    a in [-1, 1]                                   policy output (desired joint speed, normalized)
    u   <- u + alpha1 * (a * v_max - u)            command low-pass
    acc <- clamp(alpha2 * (u - v), jerk-limited, stopping envelope)   bounded by a_max, |dacc| <= j_max
    v   <- v + acc, target += v (clipped to the joint limits)
"""
from __future__ import annotations

import torch


class JointCommandFilter:
    """The command filter, framework independent (also used on the robot). All tensors [N,J], units rad/step."""

    def __init__(self, lo: torch.Tensor, hi: torch.Tensor, v_max: float, a_max: float, j_max: float,
                 alpha1: float, alpha2: float):
        self.lo, self.hi = lo, hi
        self.v_max, self.a_max, self.j_max, self.alpha1, self.alpha2 = v_max, a_max, j_max, alpha1, alpha2
        self.acc = torch.zeros_like(lo)
        self.target = torch.zeros_like(lo)
        self.u = torch.zeros_like(lo)
        self.v = torch.zeros_like(lo)

    def reset(self, q: torch.Tensor, env_ids=slice(None)):
        self.target[env_ids] = q
        self.u[env_ids] = 0.0
        self.v[env_ids] = 0.0
        self.acc[env_ids] = 0.0

    def step(self, a: torch.Tensor) -> torch.Tensor:
        self.u, self.v, self.acc, self.target = filter_step(
            a, self.u, self.v, self.acc, self.target, self.lo, self.hi,
            self.v_max, self.a_max, self.j_max, self.alpha1, self.alpha2)
        return self.target


def _v_envelope(room: torch.Tensor, a_max: float, j_max: float) -> torch.Tensor:
    """Largest speed from which the target can still stop before a joint limit, with jerk-limited braking.

    d_stop(v) = v^2 / (2 a) + v a / (2 j) (deceleration ramp then constant) <= room, solved for v.
    """
    a, j = a_max, j_max
    return (-(a * a) / j + torch.sqrt((a**4) / (j * j) + 8 * a * torch.clamp(room, min=0.0))) / 2


def filter_step(a: torch.Tensor, u: torch.Tensor, v: torch.Tensor, acc_prev: torch.Tensor, target: torch.Tensor,
                lo: torch.Tensor, hi: torch.Tensor, v_max: float, a_max: float, j_max: float,
                alpha1: float, alpha2: float):
    """Stateless filter step (exportable): returns the new (u, v, acc, target)."""
    a = torch.clamp(a, -1.0, 1.0)
    u = u + alpha1 * (a * v_max - u)
    acc_des = torch.clamp(alpha2 * (u - v), -a_max, a_max)
    # keep the speed inside the stopping envelope of both joint limits (as an acceleration target)
    acc = torch.minimum(acc_des, _v_envelope(hi - target, a_max, j_max) - v)
    acc = torch.maximum(acc, -_v_envelope(target - lo, a_max, j_max) - v)
    # jerk limit, applied last so the acceleration rate is bounded in every situation
    acc = torch.clamp(acc, acc_prev - j_max, acc_prev + j_max)
    v = v + acc
    # a target that starts outside [lo, hi] (the filter restarted at a measured joint inside the joint margin: H2-D
    # wrist pitch +-0.576 rad, margin 0.08, sagged under load, 2026-11-24) is brought inside at most v_max per step
    # instead of jumping to the limit at once; inside [lo, hi] the bounds are exactly lo / hi (training unchanged)
    lo_eff = torch.minimum(lo, target + v_max)
    hi_eff = torch.maximum(hi, target - v_max)
    target = torch.minimum(torch.maximum(target + v, lo_eff), hi_eff)
    return u, v, acc, target
