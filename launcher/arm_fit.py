# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Identification of the arm (and waist yaw) joints from an arm excitation recording (launcher/arm_excite.py).

For each side (real robot / simulator) and each excited joint: the motor torque the joint received,
    u(t) = clip(kp (q*(t - d) - q) - kd dq + tau_ff(t - d))      (q*, tau_ff: the plan; d: command delay)
minus the rigid-body torque of the robot model (inverse dynamics of the URDF incl. coupling and gravity,
UrdfTree.rnea) is what the model does not explain:
    u - tau_rigid = Ia ddq + Fv dq + Fc tanh(dq / 0.02) + b + c g(q)
rotor inertia Ia, viscous / Coulomb friction Fv / Fc (all >= 0), a constant bias torque b and a gravity scale error c
(g: the model's gravity torque of that joint). Least squares per delay candidate, the delay with the smallest residual
wins. Both sides on the plan's time line (real: wall clock since the run started, simulator: simulated time).
Simulator side: the commands follow its simulated time through the received rt/lowstate tick (a variable lag), so u
is not rebuilt from the plan there: its published tau_est IS the motor torque it applied (the simulated gravity load
excluded), y = tau_est - tau_rigid, and its own command delay is one control step (the tick spacing).
What to put into the simulator = real - simulator (the simulator's own delay / friction is not added twice).
An encoder zero offset is NOT identifiable from joint data (the controller and the measurement use the same encoder).
"""

from __future__ import annotations

import json
import os

import numpy as np

from launcher import arm_excite as AE
from launcher import dds_msgs as M

GRID_HZ = 200.0
# [s] coarse candidates (refined to DELAY_FINE around the best). Negative delays are allowed: on the H2-D the state
# is older than its timestamp, the command seemed to act 2-13 ms before it was sent; with 0 as the lower bound the fit
# sat on the bound. What goes into the simulator is clipped at 0 (fit(): apply)
DELAYS = np.arange(-0.03, 0.1001, 0.0025)
# the real side's delay from the robot's own motor torque (rt/lowstate tau_est) when it reproduces the rebuilt one:
# the delay then does not trade against viscous friction (u(d) ~ u(0) - kp d dq: with kp 300 a 10 ms delay looks like
# -3 N m s/rad of damping, the Fv >= 0 bound decided the delay). Reliable: correlation and slope of tau_est vs u
TAU_EST_MIN_CORR = 0.9
TAU_EST_SLOPE = (0.85, 1.15)
DELAY_FINE = 0.0005  # [s]
TANH_V = 0.02  # [rad/s] Coulomb friction smoothing
EXCITE_KINDS = ("stair", "stair_move", "sweep", "sweep_move", "chirp", "step", "step_hold")
PARAMS = ("armature", "viscous", "coulomb", "bias", "gravity_scale")
STAIR_PAIRS = ((0, 2), (3, 7), (4, 6))  # staircase holds at one level reached from opposite sides (0.5R, 0, -0.5R)
G_STD_MIN = 0.3  # [N m] gravity torque variation over a joint's motion needed to identify its gravity scale


def _series(d: str, side: str):
    path = os.path.join(d, M.rec_filename(side, "rt/lowstate"))
    if not os.path.isfile(path):
        return None
    ts, cols = M.load_arrays(path, "LowState_", ["q", "dq", "tau", "tick"])
    return (np.asarray(ts), {k: np.asarray(v) for k, v in cols.items()}) if len(ts) else None


def _real_time(recv, tick, window: float = 10.0):
    """State times of the real robot on the PC clock (the plan's time line) without the network jitter.

    rt/lowstate tick is the robot's millisecond counter (~1000 per second; the H2-D's runs at ~1028). Its offset to
    the PC clock is NOT constant: over a 12 min excitation it wandered by +-200 ms (the robot clock drifts non-linearly
    against the PC). A single linear map (rate + the smallest receive - tick offset, i.e. the fastest delivery of the
    whole run) put the state up to 220 ms off the commands, and the torque rebuilt from plan - state was wrong (fit
    R^2 ~ 0, delay 0, negative gravity scale). Here the offset follows the wander: the lower envelope (2nd percentile,
    the fast deliveries) of receive - tick in sliding ``window`` s windows, smoothed, interpolated per sample.
    Falls back to the receive times when tick is not such a clock."""
    tick = np.asarray(tick, float)
    recv = np.asarray(recv, float)
    if len(tick) < 50 or np.any(np.diff(tick) < 0):
        return recv
    slope = np.polyfit(recv - recv[0], tick - tick[0], 1)[0]
    if not 950.0 < slope < 1050.0:
        return recv
    tt = (tick - tick[0]) / slope
    off = recv - recv[0] - tt  # network latency + clock wander
    span = float(tt[-1] - tt[0])
    if span <= 2 * window:
        return tt + float(np.percentile(off, 2)) + recv[0]
    centres = np.arange(tt[0], tt[-1] + window / 2, window / 2)
    env = []
    for c in centres:
        m = (tt >= c - window / 2) & (tt < c + window / 2)
        env.append(float(np.percentile(off[m], 2)) if m.sum() >= 20 else np.nan)
    env = np.asarray(env)
    ok = np.isfinite(env)
    env = np.interp(centres, centres[ok], env[ok])
    env = np.convolve(np.pad(env, (1, 1), mode="edge"), np.ones(3) / 3, mode="valid")  # light smoothing
    return tt + np.interp(tt, centres, env) + recv[0]


def _smooth(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    pad = np.pad(x, (n // 2, n - 1 - n // 2), mode="edge")
    return np.convolve(pad, k, mode="valid")


def load(d: str) -> dict | None:
    path = os.path.join(d, "arm_excite.json")
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        return json.load(f)


def fit_side(d: str, meta: dict, side: str) -> dict | None:
    """Parameters of every excited joint on one side (None: no data)."""
    sd = meta["sides"].get(side) or {}
    if sd.get("reason") is None or "t_run" not in sd or sd.get("dry_run"):
        return None
    ser = _series(d, side)
    plan_path = os.path.join(d, f"arm_plan_{side}.npz")
    if ser is None or not os.path.isfile(plan_path):
        return None
    pl = np.load(plan_path)
    pq, pff = pl["q"], pl["ff"]
    rate = meta.get("rate", AE.RATE)
    pt = np.arange(len(pq)) / rate
    robot, names, slots = meta["robot"], meta["names"], meta["slots"]
    ts, cols = ser
    t = (cols["tick"] - sd["tick_run"]) / 1000.0 if side == "sim" else _real_time(ts, cols["tick"]) - sd["t_run"]
    order = np.argsort(t)
    t = t[order]
    q_all, dq_all, tau_all = cols["q"][order], cols["dq"][order], cols["tau"][order]
    steps = np.diff(np.unique(cols["tick"])) / 1000.0
    # the simulator's control step: the shortest tick spacing (the state is not published at every step)
    sim_step = float(np.percentile(steps[steps > 0], 10)) if side == "sim" and (steps > 0).any() else 0.0
    _, uniq = np.unique(t, return_index=True)
    t, q_all, dq_all, tau_all = t[uniq], q_all[uniq], dq_all[uniq], tau_all[uniq]
    e0, e1 = meta["excite"]
    t1_data = min(e1, t[-1], pt[-1])
    grid = np.arange(max(e0, t[0]) + 0.2, t1_data - 0.2, 1.0 / GRID_HZ)
    if len(grid) < 200:
        return None
    nj = len(names)
    q = np.stack([np.interp(grid, t, q_all[:, s]) for s in slots])
    dq_raw = np.stack([np.interp(grid, t, dq_all[:, s]) for s in slots])
    tau_est = np.stack([np.interp(grid, t, tau_all[:, s]) for s in slots])
    src_hz = len(t) / max(1e-6, t[-1] - t[0])
    n_s = max(3, int(round(GRID_HZ * max(0.02, 2.0 / src_hz)))) | 1  # ~20 ms (or 2 source samples), odd: no phase shift
    dq = np.stack([_smooth(x, n_s) for x in dq_raw])
    ddq = np.stack([_smooth(np.gradient(x, 1.0 / GRID_HZ), n_s) for x in dq])
    tree = AE.tree(robot, meta.get("end_effector"))  # older recordings: the default (Dex1) model they were planned with
    fixed = sd.get("fixed") or {}
    Q = dict(zip(names, q))
    tau_rigid = tree.rnea(Q, dict(zip(names, dq)), dict(zip(names, ddq)), names, fixed)
    zero = {n: np.zeros_like(grid) for n in names}
    grav = tree.rnea(Q, zero, zero, names, fixed)
    kp, kd = np.asarray(meta["kp"]), np.asarray(meta["kd"])
    lim = np.array([tree.joints[tree.by_name[n]]["effort"] or 1e9 for n in names])
    seg_mask = {}
    for sg in meta["segments"]:
        if sg["joint"] is None or sg["kind"] not in EXCITE_KINDS:
            continue
        m = (grid >= sg["t0"]) & (grid < sg["t1"])
        seg_mask[sg["joint"]] = seg_mask.get(sg["joint"], np.zeros_like(grid, bool)) | m
    # joints of each option (recorded since the options come from the URDF; older recordings: the current options,
    # which keep 0..6 = arm pairs and 7 = waist yaw)
    opt = meta.get("option_joints") or {str(o["index"]): o["joints"] for o in AE.joint_options(robot) if o["index"] is not None}
    out = {}
    for k, mask in seg_mask.items():
        idx = [names.index(n) for n in opt.get(str(k), []) if n in names]
        for j in idx:
            if mask.sum() < 100:
                continue
            def evaluate(dl):
                if side == "sim":  # the applied motor torque itself (see module doc)
                    u = tau_est[j, mask]
                else:
                    qc = np.interp(grid[mask] - dl, pt, pq[:, j])
                    ffc = np.interp(grid[mask] - dl, pt, pff[:, j])
                    u = np.clip(kp[j] * (qc - q[j, mask]) - kd[j] * dq[j, mask] + ffc, -lim[j], lim[j])
                y = u - tau_rigid[j, mask]
                X = np.stack([ddq[j, mask], dq[j, mask], np.tanh(dq[j, mask] / TANH_V), np.ones(mask.sum()), g_c], axis=1)
                free = np.ones(5, bool)
                free[4] = g_ok
                for _ in range(4):  # Ia, Fv, Fc >= 0
                    th = np.zeros(5)
                    th[free] = np.linalg.lstsq(X[:, free], y, rcond=None)[0]
                    neg = free & (np.arange(5) < 3) & (th < 0)
                    if not neg.any():
                        break
                    free &= ~neg
                r = y - X @ th
                return {"cost": float(np.sqrt(np.mean(r ** 2))), "theta": th, "delay": float(dl), "y": y, "X": X, "free": free.copy()}

            def rebuilt(dl, m):  # motor torque from the plan delayed by dl and the measured state
                qc = np.interp(grid[m] - dl, pt, pq[:, j])
                ffc = np.interp(grid[m] - dl, pt, pff[:, j])
                return np.clip(kp[j] * (qc - q[j, m]) - kd[j] * dq[j, m] + ffc, -lim[j], lim[j])

            def _tau_est_delay(j, m):
                """(delay, corr, slope) where the rebuilt torque matches tau_est best; delay None if not reliable."""
                cand = lambda ds: min(((float(np.sqrt(np.mean((rebuilt(dl, m) - tau_est[j, m]) ** 2))), float(dl)) for dl in ds))
                _, dl = cand(DELAYS)
                _, dl = cand(np.arange(max(DELAYS[0], dl - 0.003), dl + 0.003 + 1e-9, DELAY_FINE))
                u = rebuilt(dl, m)
                if np.std(u) < 1e-6 or np.std(tau_est[j, m]) < 1e-6:
                    return None, None, None
                corr = float(np.corrcoef(u, tau_est[j, m])[0, 1])
                slope = float(np.polyfit(u, tau_est[j, m], 1)[0])
                ok = corr >= TAU_EST_MIN_CORR and TAU_EST_SLOPE[0] <= slope <= TAU_EST_SLOPE[1]
                return (dl if ok else None), corr, slope

            g_mean = float(grav[j, mask].mean())
            g_c = grav[j, mask] - g_mean  # centred: the bias is not traded against the gravity scale
            g_ok = float(g_c.std()) >= G_STD_MIN  # the gravity scale needs a varying gravity torque
            if side == "sim":
                best = evaluate(0.0)
                best["delay"] = sim_step
            else:
                te_delay, te_corr, te_slope = _tau_est_delay(j, mask)
                if te_delay is not None:  # the measured motor torque fixes the delay
                    best = evaluate(te_delay)
                    best["source"] = "tau_est"
                else:  # the model's residual: coarse, then fine around the best
                    best = min((evaluate(dl) for dl in DELAYS), key=lambda b: b["cost"])
                    fine = np.arange(max(DELAYS[0], best["delay"] - 0.003), best["delay"] + 0.003 + 1e-9, DELAY_FINE)
                    best = min([best] + [evaluate(dl) for dl in fine], key=lambda b: b["cost"])
                    best["source"] = "fit"
                best["te"] = (te_corr, te_slope)
            th, y, X = best["theta"], best["y"], best["X"]
            th_out = th.copy()
            th_out[3] = th[3] - th[4] * g_mean  # bias + scale x (g - mean g)  ->  bias' + scale x g
            res = y - X @ th
            dof = max(1, len(y) - int(best["free"].sum()))
            sigma2 = float(res @ res) / dof
            try:
                cov = sigma2 * np.linalg.inv(X[:, best["free"]].T @ X[:, best["free"]])
                se = np.zeros(5)
                se[best["free"]] = np.sqrt(np.clip(np.diag(cov), 0, None))
            except np.linalg.LinAlgError:
                se = np.full(5, np.nan)
            sst = float(np.sum((y - y.mean()) ** 2)) or 1.0
            # static friction: the holding torque at one level differs by 2 Fs between reaching it from above / below
            holds = [sg for sg in meta["segments"] if sg["kind"] == "stair" and sg["joint"] == k]
            u_hold = []
            for sg in holds:
                m = (grid >= sg["t0"] + 0.6) & (grid < sg["t1"] - 0.05)
                if m.sum() < 3:
                    u_hold.append(None)
                    continue
                qc = np.interp(grid[m] - best["delay"], pt, pq[:, j])
                ffc = np.interp(grid[m] - best["delay"], pt, pff[:, j])
                u_m = tau_est[j, m] if side == "sim" else kp[j] * (qc - q[j, m]) - kd[j] * dq[j, m] + ffc
                u_hold.append(float(np.mean(u_m - tau_rigid[j, m])))
            diffs = [abs(u_hold[a] - u_hold[b]) / 2 for a, b in STAIR_PAIRS if a < len(u_hold) and b < len(u_hold)
                     and u_hold[a] is not None and u_hold[b] is not None]
            static = float(np.mean(diffs)) if diffs else None
            out[names[j]] = {
                "joint": names[j], "group": k, "samples": int(mask.sum()), "delay_ms": round(best["delay"] * 1000, 1),
                "delay_source": best.get("source", "sim"),
                "tau_est_slope": None if best.get("te", (None, None))[1] is None else round(best["te"][1], 3),
                **{p: round(float(v), 4) for p, v in zip(PARAMS, th_out)}, **{p + "_se": round(float(v), 4) for p, v in zip(PARAMS, se)},
                "gravity_identified": bool(g_ok), "gravity_std": round(float(g_c.std()), 3),
                "static": None if static is None else round(static, 4),
                "rms_model": round(float(np.sqrt(np.mean(y ** 2))), 3), "rms_fit": round(best["cost"], 3),
                "r2": round(1.0 - float(res @ res) / sst, 3),
                "tau_source": "tau_est" if side == "sim" else "plan",
                "tau_est_corr": round(float(np.corrcoef(tau_est[j, mask], np.clip(kp[j] * (np.interp(grid[mask] - best["delay"], pt, pq[:, j]) - q[j, mask]) - kd[j] * dq[j, mask] + np.interp(grid[mask] - best["delay"], pt, pff[:, j]), -lim[j], lim[j]))[0, 1]), 3)}
    return {"joints": out, "grid_hz": GRID_HZ, "source_hz": round(src_hz, 1), "duration": round(float(grid[-1] - grid[0]), 1)}


def fit(d: str) -> dict:
    """Both sides and what to put into the simulator (real - simulator)."""
    meta = load(d)
    if meta is None:
        return {"error": "不是手臂激励录制（没有 arm_excite.json）"}
    res = {"robot": meta["robot"], "end_effector": AE.end_effector(meta["robot"], meta.get("end_effector")), "sides": {}}
    for side in ("real", "sim"):
        r = fit_side(d, meta, side)
        if r:
            res["sides"][side] = r
    real, sim = res["sides"].get("real"), res["sides"].get("sim")
    if real:
        # the simulator simulates exactly the URDF rigid-body model (its own extra inertia / friction / bias are 0), so
        # what the real joint has on top of that model goes in as identified; the command delay minus the simulator's
        # own (one control step). The simulator side's fit is shown for reference.
        step_ms = 10.0
        if sim and sim["joints"]:
            step_ms = float(np.median([p["delay_ms"] for p in sim["joints"].values()]))
        apply = {}
        for name, pr in real["joints"].items():
            a = {"delay_ms": max(0.0, pr["delay_ms"] - step_ms)}
            a["static"] = pr["static"] if pr.get("static") is not None else pr["coulomb"]  # no holds: = Coulomb
            for p in PARAMS:
                a[p] = pr[p]
            for p in ("armature", "viscous", "coulomb", "static"):
                a[p] = max(0.0, a[p])
            apply[name] = {k: round(float(v), 4) for k, v in a.items()}
        res["apply"] = apply
        neg = [n.replace("_joint", "") for n, pr in real["joints"].items() if pr["delay_ms"] < 0]
        src = [pr.get("delay_source") for pr in real["joints"].values()]
        res["apply_note"] = (f"真机相对 URDF 刚体模型（末端执行器 {res['end_effector']}）的辨识结果（仿真模拟的就是该模型）；延迟减去仿真的控制步 {step_ms:.0f} ms，"
                             "小于 0 按 0 写入。"
                             f"延迟：{src.count('tau_est')} 个关节由机器人上报的电机力矩 tau_est 确定，{src.count('fit')} 个由模型残差确定（tau_est 与重建力矩不一致）。"
                             + (f"{len(neg)} 个关节延迟为负（{'、'.join(neg[:6])}{' 等' if len(neg) > 6 else ''}）：状态数据比其时间戳旧，"
                                "真机执行几乎没有延迟。" if neg else "")
                             + "写入后启动校准空场景，对这段录制“回放到仿真”再分析，比较仿真与真机的跟踪差距来验证")
    return res
