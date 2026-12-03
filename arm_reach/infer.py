# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Closed-loop inference demo / check of the reach policy, without a simulator.

The arms are an ideal joint-position plant (first-order lag ``--tau`` behind the targets, like a stiff PD); the body
(lift, waist pitch, waist yaw) is set by the motion file. The motions are the package's real-robot test sets
(assets/arm_reach/<package>/motions.json, from g1d_scene_starter/deploy/real_test): base-frame TCP goals that the
real robots reach.

    python -m arm_reach.infer --package h2d_dex1_grip_v2                 # ONNX Runtime, all sets
    python -m arm_reach.infer --package g1d_dex1_grip_v1 --backend torch --set A_right
    python -m arm_reach.infer --package r1d_dex1_grip_v1 --compare torch  # ONNX vs TorchScript on the same states

Prints per step the final TCP error of each arm (mm / deg), per back end the time per policy step, and with
--compare the largest joint-target difference between the two back ends in one step (the second back end gets the
same arm state and the first one's internal state before every step: teacher forcing, as equivalence.json).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from arm_reach import DEFAULT_PACKAGE, PACKAGES, load_policy, package_dir  # noqa: E402

N_SLOTS = 35  # rt/lowstate motor slots (the policy reads 12 / 14 waist, 15..28 arms, extra slots e.g. R1-D head 29 / 30)
WAIST_YAW_SLOT, WAIST_PITCH_SLOT = 12, 14
ARM_SLOTS = (tuple(range(22, 29)), tuple(range(15, 22)))  # right, left (= policy target order)


class IdealArms:
    """Joint-position plant: q follows the target with a first-order lag tau; dq from the motion."""

    def __init__(self, dt: float, tau: float):
        self.q, self.dq = np.zeros(N_SLOTS, np.float32), np.zeros(N_SLOTS, np.float32)
        self.a = 1.0 - math.exp(-dt / tau) if tau > 0 else 1.0
        self.dt = dt
        self.lift = 0.0

    def body(self, lift: float, pitch: float, yaw: float):
        self.lift = float(lift)
        self.q[WAIST_PITCH_SLOT], self.q[WAIST_YAW_SLOT] = pitch, yaw

    def apply(self, target14: np.ndarray):
        slots = list(ARM_SLOTS[0] + ARM_SLOTS[1])
        q0 = self.q[slots].copy()
        self.q[slots] = q0 + self.a * (target14 - q0)
        self.dq[slots] = (self.q[slots] - q0) / self.dt


def sync_state(src, dst) -> None:
    """Teacher forcing for --compare: dst gets src's whole motion state (command filter, observation histories,
    goals, goal configurations, tool) before each step, so the comparison measures ONE step of the back ends, not
    two policies that drifted apart (the compared policy's outputs never reach the arms; after a different branch of
    the safety layer its own filter state would no longer match the arms at all)."""
    import copy

    f = src.filter
    dst.set_filter_state(f.u[0], f.v[0], f.acc[0], f.target[0])
    dst._started = src._started
    dst.hist = None if src.hist is None else {k: v.clone() for k, v in src.hist.items()}
    for k in ("goal_pos_b", "goal_rot_b", "q_hint", "tool_dp", "tool_dR"):
        setattr(dst, k, getattr(src, k).clone())
    dst.goal_key = copy.copy(src.goal_key)


def _goals(step) -> np.ndarray:
    g = np.full((2, 7), np.nan, np.float32)
    for a, x in enumerate(step["goals"]):
        if x is not None:
            g[a] = x
    return g


def run(package: str, backend: str, sets: list | None, compare: str | None, tau: float, quiet: bool = False) -> dict:
    pol = load_policy(package, backend)
    ref = load_policy(package, compare) if compare else None
    motions = json.load(open(os.path.join(package_dir(package), "motions.json")))
    plant = IdealArms(pol.dt, tau)
    times, times_ref, max_diff, rows = [], [], 0.0, []
    for s in motions["sets"]:
        if sets and s["name"] not in sets:
            continue
        pol.reset()
        if ref:
            ref.reset()
        plant.q[:] = 0.0  # arms hanging (the motion files' start pose)
        plant.dq[:] = 0.0
        for k, st in enumerate(s["steps"]):
            if st.get("body") is not None:  # None: the body stays where the previous step put it
                plant.body(*st["body"])
            goals = _goals(st)
            for _ in range(int(round(st["duration"] / pol.dt))):
                if ref:
                    sync_state(pol, ref)
                t0 = time.perf_counter()
                tgt = pol.step(plant.q, plant.dq, [plant.lift, 0.0], [1.0, 1.0], goals).numpy()
                times.append(time.perf_counter() - t0)
                if ref:
                    t0 = time.perf_counter()
                    tr = ref.step(plant.q, plant.dq, [plant.lift, 0.0], [1.0, 1.0], goals).numpy()
                    times_ref.append(time.perf_counter() - t0)
                    max_diff = max(max_diff, float(np.abs(tgt - tr).max()))
                plant.apply(tgt)
            info = pol.last_info
            row = {"set": s["name"], "step": k, "poses": st.get("poses"), "pos_err_mm": info["pos_err_mm"],
                   "rot_err_deg": info["rot_err_deg"], "cbf_active": info.get("cbf_active", 0.0)}
            rows.append(row)
            if not quiet:
                e = " | ".join(f"{'RL'[a]} {row['pos_err_mm'][a]:6.1f} mm {row['rot_err_deg'][a]:5.2f} deg"
                               for a in range(2) if st["goals"][a] is not None) or "hold"
                print(f"  {s['name']:8s} step {k}  {str(st.get('poses')):28s} {e}")
    t = np.array(times[5:]) * 1000  # without the first calls (TorchScript traces, ONNX Runtime warm-up)
    out = {"package": package, "backend": backend, "steps": len(times), "ms_median": float(np.median(t)),
           "ms_p99": float(np.percentile(t, 99)), "rows": rows}
    if ref:
        tr = np.array(times_ref[5:]) * 1000
        out.update(compare=compare, compare_ms_median=float(np.median(tr)), max_target_diff_rad=max_diff)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--package", default=DEFAULT_PACKAGE["g1d"], choices=list(PACKAGES))
    ap.add_argument("--backend", default="onnx", choices=("torch", "onnx", "trt"))
    ap.add_argument("--compare", choices=("torch", "onnx", "trt"), help="second back end on the same states")
    ap.add_argument("--set", action="append", help="motion set (repeatable; default: all)")
    ap.add_argument("--tau", type=float, default=0.03, help="joint lag of the ideal arms [s]")
    ap.add_argument("--json", help="write the result here")
    a = ap.parse_args()
    print(f"{a.package} ({PACKAGES[a.package]['note']}), back end {a.backend}")
    r = run(a.package, a.backend, a.set, a.compare, a.tau)
    print(f"policy step: median {r['ms_median']:.2f} ms, p99 {r['ms_p99']:.2f} ms ({r['steps']} steps, period "
          f"{1000 * 0.02:.0f} ms)")
    if a.compare:
        print(f"{a.compare}: median {r['compare_ms_median']:.2f} ms; largest joint-target difference "
              f"{a.backend} vs {a.compare}: {r['max_target_diff_rad']:.2e} rad")
    if a.json:
        json.dump(r, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
