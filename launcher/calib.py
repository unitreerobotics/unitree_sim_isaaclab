# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Sim-to-real calibration: analysis of recordings (launcher/dds_link.py) and update of robots/sysid/<robot>.py.

Mobile base / lift (the systematic error the simulator models, robots/sysid): the real robot's command and measured
state are fitted with exactly the simulator's model (action_provider/base_response.py: dead time -> gain ->
accel / decel limit -> first-order lag, state published ``odom_latency`` later). The fitted values can be written to
robots/sysid/<robot>.py; the simulator uses them at its next start.

Joints: real vs simulated joint positions under the same commands (live mirror or replay of the real commands into
the simulator): bias, RMS / max error, time lag and tracking error per joint. Reported only (no simulator parameter
is changed automatically).
"""

from __future__ import annotations

import dataclasses
import difflib
import importlib
import json
import math
import os
import time
from typing import Optional

import numpy as np

from launcher import dds_msgs as M
from launcher import robot_profiles as P
from launcher.config import REPO
from launcher.dds_link import read_meta, rec_dir

DT = 0.01  # [s] model step (simulator control step at --step_hz 100)


# ------------------------------------------------------------------------------------------------ excitation
def excitation(axis: str, amplitude: float, repeats: int = 1) -> dict:
    """Base test sequence: steps up / down at full and half amplitude in both directions, pauses in between.

    The sequence is symmetric (forward then backward), so the robot ends near its start. Returns segments
    [[duration, lin, ang, lift], ...] and its duration / largest excursion (from the nominal response)."""
    a = float(amplitude)
    if axis == "linear":
        steps = [(2.5, a), (2.0, 0), (2.5, -a), (2.0, 0), (3.0, a / 2), (2.0, 0), (3.0, -a / 2), (2.0, 0)]
        seg = [[d, v, 0.0, 0.0] for d, v in steps]
    elif axis == "angular":
        steps = [(2.0, a), (2.0, 0), (2.0, -a), (2.0, 0), (3.0, a / 2), (2.0, 0), (3.0, -a / 2), (2.0, 0)]
        seg = [[d, 0.0, v, 0.0] for d, v in steps]
    elif axis == "lift":
        a = max(-1.0, min(1.0, a))
        steps = [(2.0, a), (1.5, 0), (2.0, -a), (1.5, 0), (2.0, a / 2), (1.5, 0), (2.0, -a / 2), (1.5, 0)]
        seg = [[d, 0.0, 0.0, v] for d, v in steps]
    else:
        raise ValueError("axis: linear | angular | lift")
    seg = [[1.0, 0.0, 0.0, 0.0]] + seg * max(1, int(repeats))
    pos, peak, col = 0.0, 0.0, {"linear": 1, "angular": 2, "lift": 3}[axis]
    for s in seg:
        pos += s[0] * s[col]
        peak = max(peak, abs(pos))
    unit = {"linear": "m", "angular": "rad", "lift": "(满速·s)"}[axis]
    return {"segments": seg, "duration": round(sum(s[0] for s in seg), 1), "max_excursion": round(peak, 2),
            "unit": unit}


# ------------------------------------------------------------------------------------------------ loading
def _topic_series(d: str, side: str, topic: str, type_name: str, fields=None):
    path = os.path.join(d, M.rec_filename(side, topic))
    if not os.path.isfile(path):
        return None
    ts, cols = M.load_series(path, type_name, fields)
    if not ts:
        return None
    return np.asarray(ts), cols


def current_sysid(robot: str):
    b = P.get_robot(robot).get("base")
    if not b:
        return None
    mod = importlib.import_module(f"robots.sysid.{b['sysid_module']}")
    mod = importlib.reload(mod)
    return getattr(mod, b["sysid_name"])


def _zoh(t_src, v_src, grid, timeout: Optional[float] = None):
    """Zero-order hold of samples onto the grid (0 before the first sample / after ``timeout`` without one)."""
    idx = np.searchsorted(t_src, grid, side="right") - 1
    out = np.where(idx >= 0, np.asarray(v_src)[np.clip(idx, 0, None)], 0.0)
    if timeout is not None:
        age = grid - np.asarray(t_src)[np.clip(idx, 0, None)]
        out = np.where((idx >= 0) & (age <= timeout), out, 0.0)
    return out


def _decimate(arr, n_max: int = 1500):
    step = max(1, int(math.ceil(len(arr) / n_max)))
    return [None if (v is None or not np.isfinite(v)) else round(float(v), 4) for v in np.asarray(arr)[::step]]


# ------------------------------------------------------------------------------------------------ base model fit
def simulate(params, cmd, latency: float = 0.0):
    """Output of the simulator's axis model (published ``latency`` later) for a command on the DT grid."""
    from action_provider.base_response import AxisResponseSim

    sim = AxisResponseSim(params, DT)
    y = np.fromiter((sim.step(float(c)) for c in cmd), dtype=float, count=len(cmd))
    k = int(round(latency / DT))
    if k > 0:
        y = np.concatenate([np.zeros(k), y[:-k]])
    return y


def _err(params, cmd, meas, mask, latency):
    y = simulate(params, cmd, latency)
    return float(np.mean(np.abs(y[mask] - meas[mask])))


def simulate_batch(delay, gain, accel, decel, tau, cmd, latency: float = 0.0):
    """The model of AxisResponseSim for P parameter sets at once (arrays of length P) -> outputs [P, N].

    Same arithmetic as action_provider/base_response.py (dead time in whole steps, gain, accel while speeding up /
    decel otherwise, first-order lag), vectorised over the parameter sets."""
    cmd = np.asarray(cmd, dtype=float)
    n, P = len(cmd), len(delay)
    k = np.maximum(0, np.round(np.asarray(delay) / DT).astype(int))
    kl = np.where(np.asarray(tau) <= 0.0, 1.0, np.minimum(1.0, DT / np.maximum(np.asarray(tau), 1e-9)))
    sa, sd = np.asarray(accel) * DT, np.asarray(decel) * DT
    gain = np.asarray(gain, dtype=float)
    r = np.zeros(P)
    y = np.zeros(P)
    out = np.empty((P, n))
    for t in range(n):
        idx = t - k
        u = np.where(idx >= 0, cmd[np.maximum(idx, 0)], 0.0) * gain
        up = (np.abs(u) > np.abs(r)) & ((r == 0.0) | ((u > 0) == (r > 0)))
        step = np.where(up, sa, sd)
        r = r + np.clip(u - r, -step, step)
        y = y + (r - y) * kl
        out[:, t] = y
    m = int(round(latency / DT))
    if m > 0:
        out = np.concatenate([np.zeros((P, m)), out[:, :-m]], axis=1)
    return out


def _grid_search(grids: dict, cmd, meas, mask, latency, chunk: int = 4000):
    """Best parameter set of the cartesian product of ``grids`` (batched simulation)."""
    names = ["delay", "gain", "accel", "decel", "tau"]
    mesh = np.meshgrid(*[np.asarray(grids[n], dtype=float) for n in names], indexing="ij")
    flat = [m.ravel() for m in mesh]
    best_e, best = np.inf, None
    for i in range(0, len(flat[0]), chunk):
        part = [f[i:i + chunk] for f in flat]
        y = simulate_batch(*part, cmd, latency)
        e = np.mean(np.abs(y[:, mask] - meas[mask]), axis=1)
        j = int(np.argmin(e))
        if e[j] < best_e:
            best_e, best = float(e[j]), {n: float(part[q][j]) for q, n in enumerate(names)}
    return best, best_e


def fit_axis(cmd, meas, mask, base, latency: float) -> tuple:
    """Joint grid search over delay, gain, accel, decel, tau (coarse, then fine around the best), verified with the
    simulator's own AxisResponseSim. Returns (AxisResponse, mean |error|)."""
    from robots.sysid import AxisResponse

    # the recording is decimated to <= 60 s of the most active part for the search (speed); the result is
    # evaluated on the whole recording
    held = mask & (np.abs(cmd) > 0.3 * np.max(np.abs(cmd)))
    g0 = float(np.clip(np.median(meas[held] / cmd[held]), 0.5, 1.5)) if held.sum() > 50 else base.gain
    sel = slice(None)
    n_max = int(60.0 / DT)
    if len(cmd) > n_max:
        act = np.convolve(np.abs(np.diff(cmd, prepend=cmd[0])) > 1e-4, np.ones(n_max), mode="valid")
        s0 = int(np.argmax(act))
        sel = slice(s0, s0 + n_max)
    c, m, k = cmd[sel], meas[sel], mask[sel].copy()
    k[: int(0.5 / DT)] = False
    coarse = {
        "delay": np.arange(0.0, 0.62, 0.02),
        "gain": np.round(g0 * np.array([0.95, 1.0, 1.05]), 3),
        "accel": np.geomspace(0.1, 12.0, 16),
        "decel": np.geomspace(0.1, 12.0, 16),
        "tau": np.array([0.0, 0.05, 0.15]),
    }
    best, _ = _grid_search(coarse, c, m, k, latency)
    for _ in range(2):  # refine around the best
        fine = {
            "delay": np.clip(best["delay"] + np.arange(-0.03, 0.031, 0.01), 0.0, None),
            "gain": np.round(best["gain"] + np.arange(-0.04, 0.041, 0.01), 3),
            "accel": best["accel"] * np.geomspace(0.8, 1.25, 7),
            "decel": best["decel"] * np.geomspace(0.8, 1.25, 7),
            "tau": np.unique(np.clip(best["tau"] + np.array([-0.04, -0.02, 0.0, 0.02, 0.04]), 0.0, None)),
        }
        best, _ = _grid_search(fine, c, m, k, latency)
    p = AxisResponse(delay=round(best["delay"], 3), gain=round(best["gain"], 3), accel=round(best["accel"], 3),
                     decel=round(best["decel"], 3), tau=round(best["tau"], 3))
    return p, _err(p, cmd, meas, mask, latency)


def analyze_base(d: str, meta: dict, sysid) -> Optional[dict]:
    robot, gear = meta["robot"], meta.get("gear") or "low"
    b = P.get_robot(robot).get("base")
    if not b or sysid is None:
        return None
    out = {"axes": {}, "notes": []}
    series = {}
    for side in ("real", "sim"):
        cmd_t, cmd_v, st_t, st_v, lift_t, lift_v, h_t, h_v = [], {}, [], {}, [], [], [], []
        for topic, ty, kind in P.robot_topics(robot, meta.get("end_effector")):
            if topic not in (b["cmd_topic"], b["state_topic"], b["lift_cmd_topic"], b["lift_state_topic"]):
                continue
            s = _topic_series(d, side, topic, ty)
            if s is None:
                continue
            ts, cols = s
            n = len(ts)
            rows = [{k: cols[k][i] for k in cols} for i in range(n)]
            if kind == "cmd":
                vals = [P.base_cmd_values(robot, gear, topic, r) for r in rows]
                if vals and "lin" in vals[0]:
                    cmd_t = ts
                    cmd_v = {"lin": np.array([v["lin"] for v in vals]), "ang": np.array([v["ang"] for v in vals])}
                if vals and "lift" in vals[0]:
                    lift_t, lift_v = ts, np.array([v["lift"] for v in vals])
            else:
                vals = [P.base_state_values(robot, gear, topic, r) for r in rows]
                if vals and "lin" in vals[0]:
                    st_t = ts
                    st_v = {"lin": np.array([v["lin"] for v in vals]), "ang": np.array([v["ang"] for v in vals])}
                if vals and "height" in vals[0]:
                    h_t, h_v = ts, np.array([v["height"] for v in vals])
        series[side] = dict(cmd_t=cmd_t, cmd_v=cmd_v, st_t=st_t, st_v=st_v, lift_t=lift_t, lift_v=lift_v,
                            h_t=h_t, h_v=h_v)
    real = series["real"]
    sim = series["sim"]
    if len(real["cmd_t"]) == 0 and len(sim["cmd_t"]) and len(sim["st_t"]):
        real = sim  # simulator-only recording: fit the simulator itself (checks the model / sysid file)
        out["notes"].append("录制中没有真机数据：拟合的是仿真自身（用于检查仿真模型）")
    if len(real["cmd_t"]) == 0 or len(real["st_t"]) == 0:
        out["notes"].append("没有底盘命令或底盘状态数据（录制时需要有人/工具驱动底盘）")
        return out
    t0 = max(real["cmd_t"][0], real["st_t"][0])
    t1 = min(real["cmd_t"][-1], real["st_t"][-1])
    if t1 - t0 < 3.0:
        out["notes"].append("底盘数据太短（< 3 s）")
        return out
    grid = np.arange(t0, t1, DT)
    latency = sysid.odom_latency
    for axis in ("lin", "ang"):
        name = "linear" if axis == "lin" else "angular"
        cmd = _zoh(real["cmd_t"], real["cmd_v"][axis], grid, sysid.cmd_timeout)
        meas = np.interp(grid, real["st_t"], real["st_v"][axis])
        thr = 0.05 if axis == "lin" else 0.1
        amp = float(np.max(np.abs(cmd))) if len(cmd) else 0.0
        res = {"excited": amp >= thr, "amplitude": round(amp, 3), "unit": "m/s" if axis == "lin" else "rad/s"}
        cur = getattr(sysid, name)
        res["current"] = dataclasses.asdict(cur)
        if not res["excited"]:
            res["note"] = f"命令幅值 {amp:.3f} 太小，未拟合（需 ≥ {thr}）"
            out["axes"][name] = res
            continue
        mask = np.ones_like(grid, dtype=bool)
        mask[: int(1.0 / DT)] = False  # model warm-up
        e_cur = _err(cur, cmd, meas, mask, latency)
        fitted, e_fit = fit_axis(cmd, meas, mask, cur, latency)
        y_cur = simulate(cur, cmd, latency)
        y_fit = simulate(fitted, cmd, latency)
        res.update(fitted=dataclasses.asdict(fitted), error_current=round(e_cur, 4), error_fitted=round(e_fit, 4),
                   improvement=round(100.0 * (1 - e_fit / e_cur), 1) if e_cur > 0 else 0.0)
        plot = {"t": _decimate(grid - grid[0]), "cmd": _decimate(cmd), "real": _decimate(meas),
                "model_current": _decimate(y_cur), "model_fitted": _decimate(y_fit)}
        if len(sim["st_t"]) and real is not sim:
            sm = np.interp(grid, sim["st_t"], sim["st_v"][axis], left=np.nan, right=np.nan)
            ok = mask & np.isfinite(sm)
            if ok.sum() > 100:
                res["sim_vs_real"] = round(float(np.mean(np.abs(sm[ok] - meas[ok]))), 4)
                plot["sim"] = _decimate(sm)
        res["plot"] = plot
        out["axes"][name] = res
    # lift speed: height rate / normalised command while the command is held
    if len(real["lift_t"]) and len(real["h_t"]) > 10:
        lgrid = np.arange(max(real["lift_t"][0], real["h_t"][0]), min(real["lift_t"][-1], real["h_t"][-1]), 0.05)
        res = {"current": sysid.lift_max_speed, "unit": "m/s"}
        if len(lgrid) > 40:
            lc = _zoh(real["lift_t"], real["lift_v"], lgrid, sysid.cmd_timeout)
            h = np.interp(lgrid, real["h_t"], real["h_v"])
            rate = np.gradient(h, 0.05)
            sel = np.abs(lc) > 0.5
            sel[1:] &= sel[:-1]
            sel[2:] &= sel[:-2]  # held for 0.15 s
            sel &= (h > 0.005) & (h < np.max(h) - 0.005)  # not at an end stop
            if sel.sum() > 10 and float(np.ptp(h)) > 0.01:
                speed = float(np.median(np.abs(rate[sel] / lc[sel])))
                res.update(fitted=round(speed, 4), samples=int(sel.sum()), travel=round(float(np.ptp(h)), 3))
            else:
                res["note"] = "升降运动不足（需要以 > 50% 指令连续升 / 降至少 1 cm）"
            res["plot"] = {"t": _decimate(lgrid - lgrid[0]), "cmd": _decimate(lc), "height": _decimate(h)}
        out["axes"]["lift"] = res
    return out


# ------------------------------------------------------------------------------------------------ joints
def analyze_joints(d: str, meta: dict) -> Optional[dict]:
    robot = meta["robot"]
    real = _topic_series(d, "real", "rt/lowstate", "LowState_", ["q"])
    sim = _topic_series(d, "sim", "rt/lowstate", "LowState_", ["q"])
    if real is None or sim is None:
        return {"joints": [], "notes": ["需要同时有真机和仿真的 rt/lowstate（镜像录制，或录制后“回放到仿真”）"]}
    cmd = _topic_series(d, "real", "rt/lowcmd", "LowCmd_", ["q", "mode", "kp"])
    rt, rq = real[0], np.asarray(real[1]["q"])
    st, sq = sim[0], np.asarray(sim[1]["q"])
    t0, t1 = max(rt[0], st[0]), min(rt[-1], st[-1])
    if t1 - t0 < 2.0:
        return {"joints": [], "notes": ["真机与仿真数据重叠不足 2 s"]}
    grid = np.arange(t0, t1, DT)
    commanded = set()
    cq = None
    if cmd is not None:
        modes, kps = np.asarray(cmd[1]["mode"]), np.asarray(cmd[1]["kp"])
        commanded = {int(i) for i in np.where(((modes == 1) & (kps > 0)).any(axis=0))[0]}
        cq = np.asarray(cmd[1]["q"])
    labels = P.get_robot(robot)["motors"]
    out = []
    idle = 0  # commanded but not moving (nothing to compare)
    n = min(rq.shape[1], sq.shape[1])
    max_lag = int(0.3 / DT)
    for i in range(n):
        r = np.interp(grid, rt, rq[:, i])
        s = np.interp(grid, st, sq[:, i])
        moving = float(np.std(r)) > 0.005
        if i not in labels and not moving:
            continue
        if not moving:
            if i in commanded:
                idle += 1
            continue
        e = s - r
        row = {"index": i, "name": labels.get(i, f"motor_{i}"), "commanded": i in commanded, "moving": moving,
               "range": round(float(np.ptp(r)), 4), "bias": round(float(np.mean(e)), 4),
               "rms": round(float(np.sqrt(np.mean(e ** 2))), 4), "max": round(float(np.max(np.abs(e))), 4)}
        if moving:
            dr, ds = np.diff(r), np.diff(s)
            if np.std(dr) > 1e-6 and np.std(ds) > 1e-6:
                lags = range(-max_lag, max_lag + 1)
                cc = [np.corrcoef(dr[max(0, -k):len(dr) - max(0, k)], ds[max(0, k):len(ds) - max(0, -k)])[0, 1]
                      for k in lags]
                k = int(np.nanargmax(cc))
                row["lag_ms"] = round(list(lags)[k] * DT * 1000.0)  # > 0: simulator behind the real robot
                row["corr"] = round(float(cc[k]), 3)
        if cq is not None and i < cq.shape[1] and i in commanded:
            c = _zoh(cmd[0], cq[:, i], grid)
            row["track_real"] = round(float(np.sqrt(np.mean((r - c) ** 2))), 4)
            row["track_sim"] = round(float(np.sqrt(np.mean((s - c) ** 2))), 4)
        row["plot"] = {"t": _decimate(grid - grid[0], 800), "real": _decimate(r, 800), "sim": _decimate(s, 800)}
        if cq is not None and i < cq.shape[1] and i in commanded:
            row["plot"]["cmd"] = _decimate(_zoh(cmd[0], cq[:, i], grid), 800)
        out.append(row)
    notes = []
    if not out:
        notes.append("关节几乎没有运动：请在录制时遥操作手臂（或回放有动作的录制）")
    if idle:
        notes.append(f"{idle} 个关节有命令但几乎没有运动（< 5 mrad 标准差），未列出")
    return {"joints": out, "notes": notes, "duration": round(float(t1 - t0), 1)}


def analyze(rid: str) -> dict:
    d = rec_dir(rid)
    meta = read_meta(rid)
    if meta is None:
        raise ValueError(f"录制不存在: {rid}")
    t0 = time.time()
    sysid = current_sysid(meta["robot"])
    result = {"id": rid, "robot": meta["robot"], "created": time.time(),
              "sim_source": meta.get("sim_source"),
              "sysid_file": f"robots/sysid/{P.get_robot(meta['robot'])['base']['sysid_module']}.py"
              if P.get_robot(meta["robot"]).get("base") else None,
              "base": analyze_base(d, meta, sysid), "joints": analyze_joints(d, meta)}
    result["elapsed"] = round(time.time() - t0, 1)
    with open(os.path.join(d, "analysis.json"), "w") as f:
        json.dump(result, f, ensure_ascii=False)
    return result


def load_analysis(rid: str) -> Optional[dict]:
    try:
        with open(os.path.join(rec_dir(rid), "analysis.json")) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


# ------------------------------------------------------------------------------------------------ apply
def _fmt(v):
    return "None" if v is None else repr(round(float(v), 4))


def _axis_src(a) -> str:
    return (f"AxisResponse(delay={_fmt(a.delay)}, gain={_fmt(a.gain)}, accel={_fmt(a.accel)}, "
            f"decel={_fmt(a.decel)}, tau={_fmt(a.tau)})")


def render_sysid(robot: str, s, note: str) -> str:
    b = P.get_robot(robot)["base"]
    return f'''# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""{s.robot} base / lift response{", identified on the real robot" if s.identified else " (nominal values)"}.

{note}
"""

from robots.sysid import AxisResponse, MobileBaseSysID

{b["sysid_name"]} = MobileBaseSysID(
    robot={json.dumps(s.robot)},
    identified={s.identified!r},
    linear={_axis_src(s.linear)},
    angular={_axis_src(s.angular)},
    lift={_axis_src(s.lift)},
    lift_max_speed={_fmt(s.lift_max_speed)},  # [m/s] at a full (normalised) lift command
    cmd_timeout={_fmt(s.cmd_timeout)},
    odom_latency={_fmt(s.odom_latency)},  # [s] published base state lags the motion
    state_rate={_fmt(s.state_rate)},  # [Hz] base state topics
    source={json.dumps(s.source, ensure_ascii=False)},
)
'''


def apply(rid: str, axes: list, dry_run: bool = False) -> dict:
    """Write the fitted values of ``axes`` (linear / angular / lift) to robots/sysid/<robot>.py."""
    from robots.sysid import AxisResponse

    res = load_analysis(rid)
    meta = read_meta(rid)
    if not res or not res.get("base"):
        raise ValueError("请先分析这段录制（需要底盘数据）")
    robot = meta["robot"]
    b = P.get_robot(robot)["base"]
    cur = current_sysid(robot)
    new = cur
    applied = []
    for axis in axes:
        a = res["base"]["axes"].get(axis) or {}
        if a.get("fitted") is None:
            raise ValueError(f"{axis} 没有拟合结果")
        if axis == "lift":
            new = dataclasses.replace(new, lift_max_speed=float(a["fitted"]))
        else:
            new = dataclasses.replace(new, **{axis: AxisResponse(**a["fitted"])})
        applied.append(axis)
    if not applied:
        raise ValueError("请选择要写入的轴")
    when = time.strftime("%Y-%m-%d %H:%M")
    src = f"launcher calibration {when}, recording {rid} ({', '.join(applied)})"
    real_data = not any("没有真机数据" in n for n in res["base"].get("notes", []))
    new = dataclasses.replace(new, identified=new.identified or real_data, source=src)
    fits = "; ".join(
        f"{ax}: mean |e| {res['base']['axes'][ax].get('error_current')} -> {res['base']['axes'][ax].get('error_fitted')}"
        for ax in applied if ax != "lift")
    note = (f"Calibrated with the Unitree Sim Launcher (launcher/calib.py) on {when} from recording\n{rid}"
            f" (DDS domain 0 real robot{', ' + meta.get('real_iface') if meta.get('real_iface') else ''}).\n"
            f"Applied: {', '.join(applied)}. {fits}\n"
            f"Fitted model: command -> dead time -> gain -> accel / decel limit -> first-order lag; the published state\n"
            f"lags by odom_latency (kept). Previous source: {cur.source}")
    path = os.path.join(REPO, "robots", "sysid", f"{b['sysid_module']}.py")
    old_src = open(path, encoding="utf-8").read()
    import ast

    prev_doc = ast.get_docstring(ast.parse(old_src)) or ""
    if prev_doc:  # keep the earlier identification notes below the new ones
        note += "\n\nPrevious notes:\n" + "\n".join("    " + l if l else "" for l in prev_doc.splitlines())
    new_src = render_sysid(robot, new, note)
    diff = "".join(difflib.unified_diff(old_src.splitlines(True), new_src.splitlines(True),
                                        f"a/robots/sysid/{b['sysid_module']}.py", f"b/robots/sysid/{b['sysid_module']}.py"))
    if not dry_run:
        backup = os.path.join(rec_dir(rid), f"sysid_before_{b['sysid_module']}_{time.strftime('%H%M%S')}.py")
        with open(backup, "w", encoding="utf-8") as f:
            f.write(old_src)
        compile(new_src, path, "exec")  # never write a broken module
        with open(path, "w", encoding="utf-8") as f:
            f.write(new_src)
    return {"file": os.path.relpath(path, REPO), "diff": diff, "applied": applied, "written": not dry_run}
