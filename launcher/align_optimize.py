# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""End-to-end (position-space) optimisation of the arm joint parameters (design/sim2real_joint_optimize_zh.md).

``launcher/arm_fit.py`` identifies the joint parameters in torque space; on the simulator the identified armature /
friction / bias / gravity-scale did not improve the position error. This module optimises the same parameters
directly against the position error:

    min_theta  RMS( q_sim(theta) - q_real )

evaluated by replaying the real robot's excitation commands in the simulator (the simulator-side evaluation is
injected - ``evaluate`` below - so this module is testable offline against recorded data and only wires to the
simulator in a later step).

``theta`` is a dict {joint_name: {armature, coulomb, bias, gravity_scale}} (the viscous term was ~0 on the real
robot and is not optimised here, but is kept in the output for completeness).
"""

from __future__ import annotations

import json
import math
import os
from typing import Callable, Optional

import numpy as np

from launcher import dds_msgs as M
from launcher.dds_link import rec_dir, read_meta

_DEG = 180.0 / math.pi
PARAMS = ("armature", "coulomb", "bias", "gravity_scale")  # default set; viscous ~0 on the real arm joints
ALL_PARAMS = ("armature", "viscous", "coulomb", "bias", "gravity_scale")  # what ``params`` may choose from


# ------------------------------------------------------------------------------------------------ loading
def load_excitation(rid: str) -> dict:
    """The excitation segment of a recording: the real lowcmd frames and the real lowstate, on the plan's time line
    (seconds since ``t_run``), with the joint names / motor slots."""
    d = rec_dir(rid)
    meta = read_meta(rid)
    if meta is None:
        raise ValueError(f"录制不存在: {rid}")
    with open(os.path.join(d, "arm_excite.json")) as f:
        ae = json.load(f)
    if "t_run" not in (ae.get("sides") or {}).get("real", {}):
        raise ValueError("这段录制没有真机激励（arm_excite.json 缺 sides.real.t_run）")
    t_run = ae["sides"]["real"]["t_run"]
    e0, e1 = ae["excite"]
    ramp = float(ae.get("ramp") or 0.0)  # "move to the working pose" before the excitation
    warm_start = e0 - ramp  # replay from here so the simulator reaches the working pose before the excitation
    ct, cc = M.load_arrays(os.path.join(d, "real__rt__lowcmd.bin"), "LowCmd_", ["q", "dq", "tau", "kp", "kd", "mode"])
    rt, rc = M.load_arrays(os.path.join(d, "real__rt__lowstate.bin"), "LowState_", ["q", "dq"])
    cm = (ct >= t_run + warm_start) & (ct <= t_run + e1)
    rm = (rt >= t_run + warm_start) & (rt <= t_run + e1)
    if cm.sum() < 100 or rm.sum() < 100:
        raise ValueError("激励段内命令 / 状态不足")
    return {
        "robot": meta["robot"], "names": ae["names"], "slots": ae["slots"],
        "excite": (e0, e1), "t_run": t_run, "ramp": ramp, "warm_start": warm_start,
        "cmd_t": np.asarray(ct[cm], float) - t_run,
        "cmd": {k: np.asarray(v[cm]) for k, v in cc.items()},       # [n_frame, n_motor]
        "real_t": np.asarray(rt[rm], float) - t_run,
        "real_q": np.asarray(rc["q"][rm]),                          # [n_state, n_motor]
        "real_dq": np.asarray(rc["dq"][rm]),
        "segments": ae.get("segments") or [],                       # plan time line, for choosing a window
    }


def real_state_at(ex: dict, t: float, slots: list) -> tuple:
    """The real joint positions / velocities of the motor ``slots`` at plan time ``t`` (the replay's start state)."""
    q = [float(np.interp(t, ex["real_t"], ex["real_q"][:, s])) for s in slots]
    dq = [float(np.interp(t, ex["real_t"], ex["real_dq"][:, s])) for s in slots]
    return q, dq


# ------------------------------------------------------------------------------------------------ objective
def rms_objective(sim_q: np.ndarray, sim_t: np.ndarray, ex: dict, joints: Optional[list] = None,
                  dt: float = 0.01) -> dict:
    """Position RMS per joint (degrees) of ``sim_q`` against the recorded real positions, on the excitation time grid.

    ``sim_q`` [n, n_motor], ``sim_t`` [n] (seconds since t_run). ``ex`` is ``load_excitation``'s output. Returns
    {summary: {median_deg, p95_deg, worst}, per_joint: {name: rms_deg}, n}. ``joints``: restrict to these names."""
    names, slots = ex["names"], ex["slots"]
    want = set(joints) if joints else set(names)
    t0 = max(float(sim_t[0]), float(ex["real_t"][0]), float(ex["excite"][0]))
    t1 = min(float(sim_t[-1]), float(ex["real_t"][-1]), float(ex["excite"][1]))
    grid = np.arange(t0, t1, dt)
    out, bias = {}, {}
    for name, slot in zip(names, slots):
        if name not in want:
            continue
        if slot >= sim_q.shape[1] or slot >= ex["real_q"].shape[1]:
            continue
        s = np.interp(grid, sim_t, np.asarray(sim_q)[:, slot])
        r = np.interp(grid, ex["real_t"], np.asarray(ex["real_q"])[:, slot])
        out[name] = float(np.sqrt(np.mean((s - r) ** 2))) * _DEG
        bias[name] = float(np.mean(s - r)) * _DEG  # sim - real, sign: > 0 means the simulator leads
    if not out:
        return {"summary": {"mean_deg": None, "median_deg": None, "p95_deg": None, "worst": None},
                "per_joint": {}, "per_joint_bias": {}, "n": 0}
    vals = sorted(out.values())
    p95 = vals[min(len(vals) - 1, int(math.ceil(0.95 * len(vals)) - 1))]
    worst = max(out, key=lambda n: out[n])
    # mean_deg is the optimisation target: the median only follows the middle joint and ignores the others
    return {"summary": {"mean_deg": round(float(np.mean(vals)), 4), "median_deg": round(vals[len(vals) // 2], 3),
                        "p95_deg": round(p95, 3),
                        "worst": {"name": worst, "value": round(out[worst], 3)}},
            "per_joint": {n: round(v, 3) for n, v in out.items()},
            "per_joint_bias": {n: round(v, 3) for n, v in bias.items()}, "n": len(out)}


# ------------------------------------------------------------------------------------------------ theta <-> vector
def theta_to_vector(theta: dict, joints: list, bounds: dict, params=PARAMS) -> np.ndarray:
    """theta {name: {p: value}} -> normalised vector in [0,1]^n using ``bounds`` (per-parameter [lo, hi])."""
    x = []
    for name in joints:
        for p in params:
            lo, hi = bounds[p]
            x.append((float(theta.get(name, {}).get(p, 0.0)) - lo) / (hi - lo))
    return np.asarray(x, float)


def vector_to_theta(x: np.ndarray, joints: list, bounds: dict, include: Optional[list] = None, params=PARAMS) -> dict:
    """Normalised vector -> theta dict. ``include``: optional subset of ``params`` to populate (others stay 0)."""
    inc = set(include or params)
    theta, k = {}, 0
    for name in joints:
        row = {}
        for p in params:
            lo, hi = bounds[p]
            row[p] = round(float(lo + float(x[k]) * (hi - lo)), 5) if p in inc else 0.0
            k += 1
        theta[name] = row
    return theta


# ------------------------------------------------------------------------------------------------ optimiser
def differential_evolution(objective: Callable[[np.ndarray], float], bounds: dict, joints: list,
                           seed: int = 0, popsize: int = 8, max_iter: int = 20, tol: float = 1e-3,
                           init: Optional[list] = None,
                           progress: Optional[Callable[[int, float, np.ndarray], None]] = None,
                           params=PARAMS) -> dict:
    """Small DE optimiser over the normalised parameter vector (no scipy dependency). ``objective``: normalised
    vector -> scalar cost. ``init``: theta dicts put into the first population (e.g. all-zero and the current
    identification), so the result is never worse than them. Returns {best: theta dict, best_cost, history}."""
    n = len(joints) * len(params)
    popsize = max(4, int(popsize), len(init or []) + 3)  # DE needs three distinct donors
    rng = np.random.default_rng(seed)
    pop = rng.uniform(0.0, 1.0, (popsize, n))
    for i, theta in enumerate(init or []):
        pop[i] = np.clip(theta_to_vector(theta, joints, bounds, params), 0.0, 1.0)
    costs = np.array([objective(p) for p in pop])
    best_i = int(np.argmin(costs))
    history = [float(costs[best_i])]
    for it in range(max_iter):
        trial = np.empty_like(pop)
        for i in range(popsize):
            a, b, c = pop[rng.choice([j for j in range(popsize) if j != i], 3, replace=False)]
            m = np.clip(a + 0.8 * (b - c), 0.0, 1.0)
            mask = rng.random(n) < 0.7
            if not mask.any():
                mask[rng.integers(n)] = True
            trial[i] = np.where(mask, m, pop[i])
        tcost = np.array([objective(t) for t in trial])
        improve = tcost < costs
        pop[improve] = trial[improve]
        costs[improve] = tcost[improve]
        best_i = int(np.argmin(costs))
        history.append(float(costs[best_i]))
        if progress:
            progress(it, float(costs[best_i]), pop[best_i])
        if float(costs[best_i]) < tol:
            break
    return {"best": vector_to_theta(pop[best_i], joints, bounds, params=params), "best_cost": float(costs[best_i]),
            "history": history, "evaluations": (max_iter + 1) * popsize}


# ------------------------------------------------------------------------------------------------ write back
def apply(robot: str, result: dict, rid: str, dry_run: bool = False) -> dict:
    """Write the optimised joint parameters (``result``: sim_api ``align_optimize``) into robots/sysid/<robot>.py.

    Refused unless the held-out window shows the optimised set beats the current identification (the optimisation
    window alone can be overfitted). Written as optimised: static = coulomb (one friction value was optimised) and
    viscous 0 (not part of the optimisation); the command delays are kept."""
    import ast
    import dataclasses
    import difflib
    import time

    from launcher import calib
    from launcher import robot_profiles as P
    from launcher.config import REPO
    from robots.sysid import JointSysID

    val = result.get("validation") or {}
    if val.get("best") is None or val.get("current") is None:
        raise ValueError("结果里没有留出验证（缺 --val-window）：不写入")
    if not val["best"] < val["current"]:
        raise ValueError(f"留出窗口上优化结果 {val['best']:.3f}° 不比当前辨识 {val['current']:.3f}° 好：不写入")
    cur = calib.current_sysid(robot)
    joints = dict(cur.joints or {})
    for name, p in result["best"].items():
        old = joints.get(name)
        joints[name] = JointSysID(delay=old.delay if old else 0.0, armature=p.get("armature", 0.0),
                                  viscous=p.get("viscous", 0.0), coulomb=p.get("coulomb", 0.0),
                                  static=p.get("coulomb", 0.0), bias=p.get("bias", 0.0),
                                  gravity_scale=p.get("gravity_scale", 0.0))
    when = time.strftime("%Y-%m-%d %H:%M")
    src = f"launcher end-to-end position optimisation {when}, recording {rid}"
    new = dataclasses.replace(cur, joints=joints, joints_source=src)
    tr = result.get("train") or {}
    r4 = lambda v: None if v is None else round(float(v), 4)  # noqa: E731
    note = (f"Joints {', '.join(result['best'])} optimised end to end in position space (launcher/align_optimize.py, "
            f"sim_api align_optimize) on {when} from recording {rid}:\nthe recorded real commands replayed in the "
            f"simulator from the real state, mean joint position RMS minimised (differential evolution, "
            f"{result.get('evaluations')} replays).\nOptimised windows {result.get('windows')} s: all-zero "
            f"{r4(tr.get('zero'))} deg, previous {r4(tr.get('current'))} deg, optimised {r4(tr.get('best'))} deg.\n"
            f"Held-out windows {val.get('windows')} s: all-zero {val.get('zero')} deg, previous {val.get('current')} deg, "
            f"optimised {val.get('best')} deg.")
    b = P.get_robot(robot)["base"]
    path = os.path.join(REPO, "robots", "sysid", f"{b['sysid_module']}.py")
    old_src = open(path, encoding="utf-8").read()
    prev_doc = ast.get_docstring(ast.parse(old_src)) or ""
    if prev_doc:
        note += "\n\nPrevious notes:\n" + "\n".join("    " + line if line else "" for line in prev_doc.splitlines())
    new_src = calib.render_sysid(robot, new, note)
    compile(new_src, path, "exec")  # never write a broken module
    diff = "".join(difflib.unified_diff(old_src.splitlines(True), new_src.splitlines(True),
                                        f"a/robots/sysid/{b['sysid_module']}.py", f"b/robots/sysid/{b['sysid_module']}.py"))
    if not dry_run:
        backup = os.path.join(rec_dir(rid), f"sysid_before_{b['sysid_module']}_{time.strftime('%H%M%S')}.py")
        with open(backup, "w", encoding="utf-8") as f:
            f.write(old_src)
        with open(path, "w", encoding="utf-8") as f:
            f.write(new_src)
    return {"file": os.path.relpath(path, REPO), "diff": diff, "written": not dry_run}


if __name__ == "__main__":
    import sys

    ex = load_excitation(sys.argv[1])
    print(f"robot={ex['robot']} frames={len(ex['cmd_t'])} real={len(ex['real_t'])} excite={ex['excite']}")
