# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Simulation API inside the simulator process (``sim_main.py --sim_api``; off by default, sim_main.py unchanged then).

What only the simulator process can do: pause / resume, a stepped mode (the simulation advances only on request,
optionally with joint targets), reset with a seed, synchronous state of robot / objects / rewards / terminations,
episode information, and a manifest generated from the running configuration (joints, limits, action space,
cameras, reward and termination terms).

Transport: ZMQ REQ/REP on ``127.0.0.1:<--sim_api_port>`` (default 55570), JSON ``{"id", "cmd", "args"}`` ->
``{"ok", "data" | "error", "code", "request_id", "tick", "sim_time"}``. The launcher (launcher/sim_api_client.py)
exposes it to the UI, the Python SDK, HTTP and MCP; it is not meant to be exposed to a network.

Threading: the ZMQ thread only queues requests (bounded queue, timeouts); everything that touches Isaac Lab runs
in the simulator's main loop (``process()`` / ``after_step()``), between two control steps.

Modes:
* ``realtime`` (default): the control loop runs at --step_hz as before (DDS / teleoperation); ``pause`` / ``resume``.
* ``stepped``: the loop only renders until ``step(n)`` is requested; the n steps run without real-time pacing.
Joint targets (``set_joint_targets``, in both modes; or given to ``step``) override the action provider for those
joints until ``clear_joint_targets`` / ``reset`` / a mode switch; the joints move to them and hold them (like the real
motors hold their last command), the other joints follow the provider (DDS). In real time the simulation keeps
running meanwhile (objects, the base's momentum); for reproducible runs use the stepped mode.
"""

from __future__ import annotations

import json
import math
import os
import queue
import subprocess
import threading
import time
import traceback
from typing import Optional

import torch

ERRORS = ("INVALID_ARGUMENT", "NOT_FOUND", "UNSUPPORTED_CAPABILITY", "INVALID_SIM_STATE", "CONTROL_CONFLICT",
          "TIMEOUT", "BACKEND_ERROR", "PERMISSION_DENIED", "RESOURCE_EXHAUSTED")
MAX_STEPS = 100_000  # per step request
MODES = ("realtime", "stepped")


class ApiError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


def _t(x):
    """Tensor of an Isaac Lab 3 data field (warp array with .torch, or tensor)."""
    return x.torch if hasattr(x, "torch") else x


def _f(x, nd: int = 5):
    v = float(x)
    return round(v, nd) if math.isfinite(v) else None


def _lst(t, nd: int = 5):
    return [_f(v, nd) for v in t.reshape(-1).tolist()]


class _Request:
    __slots__ = ("cmd", "args", "id", "event", "reply", "cancelled")

    def __init__(self, cmd, args, rid):
        self.cmd, self.args, self.id = cmd, args, rid
        self.event = threading.Event()
        self.reply = None
        self.cancelled = False


class SimApiServer:
    def __init__(self, env, env_cfg, args_cli, controller, port: int = 55570, host: str = "127.0.0.1",
                 mode: str = "realtime"):
        if mode not in MODES:
            raise ValueError(f"--sim_api_mode: {' | '.join(MODES)}")
        self.env, self.env_cfg, self.args, self.controller = env, env_cfg, args_cli, controller
        self.host, self.port = host, port
        self.mode = mode
        self.paused = False
        self.queue: "queue.Queue[_Request]" = queue.Queue(maxsize=64)
        self._step_job: Optional[dict] = None
        self._running = False
        self.tick = 0  # control steps run since start
        self.episode = {"id": 0, "seed": int(getattr(args_cli, "seed", 0)), "start_tick": 0, "started": time.time()}
        self._last_episode_len = None
        # action override (joint targets) on top of the running action provider
        from action_provider.action_provider_api import ApiActionOverride

        self.rl_mode = bool(getattr(controller.config, "use_rl_action_mode", False))
        self.override = None
        if not self.rl_mode and controller.action_provider is not None:
            self.override = ApiActionOverride(controller.action_provider, env)
            controller.action_provider = self.override
        self.manifest = self._build_manifest()
        if mode == "stepped":
            controller.set_pacing(False)

    # ================================================================== transport (ZMQ thread)
    def start(self):
        import zmq

        self._ctx = zmq.Context.instance()
        self._sock = self._ctx.socket(zmq.REP)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.bind(f"tcp://{self.host}:{self.port}")  # raises if the port is in use
        self._running = True
        threading.Thread(target=self._serve, daemon=True, name="sim_api").start()
        print(f"[sim_api] listening on tcp://{self.host}:{self.port} (mode {self.mode})")

    def stop(self):
        self._running = False

    def _serve(self):
        import zmq

        poller = zmq.Poller()
        poller.register(self._sock, zmq.POLLIN)
        while self._running:
            if not dict(poller.poll(200)):
                continue
            try:
                raw = self._sock.recv()
            except zmq.ZMQError:
                continue
            reply = self._dispatch(raw)
            try:
                self._sock.send(json.dumps(reply, ensure_ascii=False, default=str).encode())
            except zmq.ZMQError:
                pass
        self._sock.close()

    def _dispatch(self, raw: bytes) -> dict:
        try:
            msg = json.loads(raw)
            cmd, args, rid = msg.get("cmd"), msg.get("args") or {}, msg.get("id")
        except ValueError:
            return self._err(None, "INVALID_ARGUMENT", "request is not JSON")
        if cmd == "ping":
            return self._ok(rid, {"pong": True, "mode": self.mode, "paused": self.paused})
        if cmd == "manifest":  # static, built at start
            return self._ok(rid, self.manifest)
        req = _Request(cmd, args, rid)
        try:
            self.queue.put_nowait(req)
        except queue.Full:
            return self._err(rid, "RESOURCE_EXHAUSTED", "request queue full")
        timeout = float(args.get("timeout") or (600.0 if cmd == "step" else 30.0))
        if not req.event.wait(timeout):
            req.cancelled = True  # a request that has not started is dropped; a running step completes
            return self._err(rid, "TIMEOUT", f"no result within {timeout:.0f} s (the command may still complete)")
        return req.reply

    def _ok(self, rid, data):
        return {"ok": True, "request_id": rid, "data": data, "tick": self.tick, "sim_time": self._sim_time()}

    def _err(self, rid, code, message):
        return {"ok": False, "request_id": rid, "code": code, "error": message, "tick": self.tick,
                "sim_time": self._sim_time()}

    def _sim_time(self) -> float:
        return round(self.tick * float(self.env.step_dt), 6)

    # ================================================================== main loop hooks
    def process(self, budget: int = 16):
        """Handle queued requests (main thread, between two control steps)."""
        for _ in range(budget):
            try:
                req = self.queue.get_nowait()
            except queue.Empty:
                return
            if req.cancelled:
                continue
            try:
                data = self._handle(req)
                if data is _PENDING:  # completed later (step)
                    continue
                req.reply = self._ok(req.id, data)
            except ApiError as e:
                req.reply = self._err(req.id, e.code, str(e))
            except Exception as e:
                traceback.print_exc()
                req.reply = self._err(req.id, "BACKEND_ERROR", f"{type(e).__name__}: {e}")
            req.event.set()

    def should_step(self) -> bool:
        """Run a control step in this loop iteration?"""
        if self.mode == "realtime":
            return not self.paused
        return self._step_job is not None

    def idle(self):
        """Loop iteration without a control step: keep the viewport / livestream alive."""
        try:
            self.env.sim.render()
        except Exception:
            pass
        time.sleep(0.02)

    def after_step(self):
        """After a control step (main thread)."""
        self.tick += 1
        self._track_episode()
        job = self._step_job
        if job is None:
            return
        job["done"] += 1
        try:
            job["reward"] += float(_t(self.env.reward_buf)[0]) if getattr(self.env, "reward_buf", None) is not None else 0.0
        except Exception:
            pass
        term = self._terminations()
        if any(term.values()):
            job["terminated_at"] = job["terminated_at"] or self.tick
            job["terminations"] = {k: v for k, v in term.items() if v}
        if job["done"] >= job["n"] or (job["until_done"] and any(term.values())):
            self._step_job = None
            req = job["req"]
            req.reply = self._ok(req.id, {"steps": job["done"], "reward_sum": _f(job["reward"]),
                                          "terminated_at_tick": job["terminated_at"],
                                          "terminations": job["terminations"], "state": self._state(job["fields"])})
            req.event.set()

    def _track_episode(self):
        try:
            n = int(_t(self.env.episode_length_buf)[0])
        except Exception:
            return
        if self._last_episode_len is not None and n < self._last_episode_len:  # auto reset (termination)
            self.episode = {"id": self.episode["id"] + 1, "seed": self.episode["seed"], "start_tick": self.tick,
                            "started": time.time(), "auto_reset": True}
        self._last_episode_len = n

    # ================================================================== commands (main thread)
    def _handle(self, req: _Request):
        cmd, a = req.cmd, req.args
        if cmd == "get_state":
            return self._state(a.get("fields"))
        if cmd == "get_status":
            return self._status()
        if cmd == "pause":
            self._need_mode("realtime", "pause")
            self.paused = True
            return self._status()
        if cmd == "resume":
            self._need_mode("realtime", "resume")
            self.paused = False
            self.controller.set_pacing(True)
            return self._status()
        if cmd == "set_mode":
            mode = a.get("mode")
            if mode not in MODES:
                raise ApiError("INVALID_ARGUMENT", f"mode: {' | '.join(MODES)}")
            if self._step_job is not None:
                raise ApiError("INVALID_SIM_STATE", "a step request is running")
            previous, self.mode, self.paused = self.mode, mode, False
            self.controller.set_pacing(mode == "realtime")
            if self.override and mode != previous:
                self.override.clear()  # a mode switch starts without targets (DDS / teleoperation owns the joints)
            return self._status()
        if cmd == "step":
            return self._step(req)
        if cmd == "set_joint_targets":  # both modes
            self._set_targets(a.get("targets"))
            return {"overridden": self.override.overridden}
        if cmd == "align_optimize":
            return self._align_optimize(a)
        if cmd == "get_inertia":
            return self._get_inertia(a.get("joint"))
        if cmd == "clear_joint_targets":
            if self.override:
                self.override.clear()
            return {"overridden": {}}
        if cmd == "reset":
            return self._reset(a.get("seed"))
        if cmd == "get_episode":
            return self._episode_info()
        raise ApiError("NOT_FOUND", f"unknown command {cmd!r}")

    def _need_mode(self, mode: str, what: str):
        if self.mode != mode:
            raise ApiError("INVALID_SIM_STATE", f"{what} needs mode {mode!r} (current {self.mode!r}; set_mode)")

    def _set_targets(self, targets):
        if self.override is None:
            raise ApiError("UNSUPPORTED_CAPABILITY", "joint targets are not supported for this task (RL action mode)")
        if not isinstance(targets, dict) or not targets:
            raise ApiError("INVALID_ARGUMENT", "targets: {joint_name: position_rad}")
        lim = self.manifest["joints"]
        clean = {}
        for name, q in targets.items():
            if name not in self.override._index:
                raise ApiError("INVALID_ARGUMENT", f"unknown joint {name!r} (see manifest.joints)")
            try:
                q = float(q)
            except (TypeError, ValueError):
                raise ApiError("INVALID_ARGUMENT", f"{name}: not a number")
            if not math.isfinite(q):
                raise ApiError("INVALID_ARGUMENT", f"{name}: not finite")
            lo, hi = lim[name]["limits"]
            if lo is not None and hi is not None and not (lo - 1e-6 <= q <= hi + 1e-6):
                raise ApiError("INVALID_ARGUMENT", f"{name}: {q:.4f} outside the limits [{lo}, {hi}]")
            clean[name] = q
        self.override.set_targets(clean)

    def _step(self, req: _Request):
        a = req.args
        self._need_mode("stepped", "step")
        if self._step_job is not None:
            raise ApiError("INVALID_SIM_STATE", "a step request is already running")
        try:
            n = int(a.get("n", 1))
        except (TypeError, ValueError):
            raise ApiError("INVALID_ARGUMENT", "n: integer")
        if not 1 <= n <= MAX_STEPS:
            raise ApiError("INVALID_ARGUMENT", f"n: 1 .. {MAX_STEPS}")
        if a.get("targets"):
            self._set_targets(a["targets"])
        self._step_job = {"req": req, "n": n, "done": 0, "reward": 0.0, "terminated_at": None, "terminations": {},
                          "until_done": bool(a.get("until_done")), "fields": a.get("fields")}
        return _PENDING

    def _reset(self, seed):
        if self._step_job is not None:
            raise ApiError("INVALID_SIM_STATE", "a step request is running")
        if seed is not None:
            try:
                seed = int(seed)
            except (TypeError, ValueError):
                raise ApiError("INVALID_ARGUMENT", "seed: integer")
        if self.override:
            self.override.clear()
        with torch.inference_mode():
            self.env.reset(seed=seed)
        self.episode = {"id": self.episode["id"] + 1, "seed": seed if seed is not None else self.episode["seed"],
                        "start_tick": self.tick, "started": time.time(), "auto_reset": False}
        self._last_episode_len = None
        return {"episode": self._episode_info(), "state": self._state(None)}

    def _align_optimize(self, a):
        """End-to-end (position-space) optimisation of the arm joint parameters (design/sim2real_joint_optimize_zh.md).

        Replays the recorded excitation commands in-process (the action provider's replay source, not DDS), changing
        the armature / friction / bias / gravity-scale between replays, and minimises the position RMS against the
        recorded real joints. BLOCKS the main loop until it finishes (the simulator does not render meanwhile)."""
        import numpy as np

        from launcher import align_optimize as AO

        rid = a.get("rid")
        if not rid:
            raise ApiError("INVALID_ARGUMENT", "rid: recording id")
        ex = AO.load_excitation(rid)
        all_joints = list(ex["names"])  # waist yaw (torso_Joint) included: its excitation is the last segment
        joints = [n for n in (a.get("joints") or all_joints) if n in all_joints]
        if not joints:
            raise ApiError("INVALID_ARGUMENT", "joints: none of the excited joints")
        ap = self.controller.action_provider
        if ap is None or not hasattr(ap, "set_replay_commands"):
            raise ApiError("UNSUPPORTED_CAPABILITY", "the action provider has no replay source (align_optimize)")

        step_dt = float(self.env.step_dt)
        bounds = {"armature": (0.0, 0.08), "viscous": (0.0, 0.5), "coulomb": (0.0, 1.5), "bias": (-1.0, 1.0),
                  "gravity_scale": (-0.5, 0.5)}
        params = tuple(a.get("params") or AO.PARAMS)  # e.g. the waist yaw: no gravity torque, a viscous term
        if any(p not in AO.ALL_PARAMS for p in params):
            raise ApiError("INVALID_ARGUMENT", f"params: from {list(AO.ALL_PARAMS)}")
        for k, v in (a.get("bounds") or {}).items():  # e.g. the waist yaw: Coulomb friction identified at ~3 N m
            if k not in bounds or len(v) != 2 or float(v[1]) <= float(v[0]):
                raise ApiError("INVALID_ARGUMENT", f"bounds.{k}: [lo, hi] of one of {list(bounds)}")
            bounds[k] = (float(v[0]), float(v[1]))
        # windows [t0, t1] of the plan (seconds since t_run), each replayed alone from the real robot's state at t0:
        # the waist yaw excitation is the plan's last segment (minute 7), and a joint held still reacts to the arm motion
        # of another segment, so the cost of several windows is their duration-weighted mean. Without one: the whole
        # excitation, replayed from the move to the working pose.
        wl = a.get("windows") or ([a["window"]] if a.get("window") else None)
        if wl:
            wl = [[float(v[0]), float(v[1])] for v in wl]
            if any(w[1] <= w[0] for w in wl):
                raise ApiError("INVALID_ARGUMENT", "window(s): [t0, t1] seconds since t_run, t1 > t0")
        else:
            wl = [[float(ex["warm_start"]), float(ex["excite"][1])]]
        pd_target = ap._pd_target.tolist()  # Isaac joint indices of the arm / waist-yaw joints
        pd_slots = list(ap._pd_slots)       # their lowcmd motor slots (15..28, 12)
        pd_names = list(ap._pd_names)       # joint names, aligned with pd_target / pd_slots
        n_motor = max(max(pd_slots) + 1, 29)
        robot = self.env.scene["robot"]
        jpos_t = robot.data.joint_pos.torch
        js = getattr(getattr(ap, "SYSID", None), "joints", None) or {}
        # the simulator's own parameters of every PD joint: joints not optimised (or left out with ``joints``) keep
        # them during the replays instead of being zeroed
        full = {n: {k: getattr(j, k) for k in ("armature", "viscous", "coulomb", "static", "bias", "gravity_scale")}
                for n, j in js.items()}

        arm_kp_scale = float(a.get("arm_kp_scale", 1.0))  # diagnostic: scale the arm slots' kp (not the waist yaw, 12)

        def commands(start, n_steps):
            grid = start + np.arange(n_steps) * step_dt  # seconds since t_run, on the simulator's step grid
            idx = np.clip(np.searchsorted(ex["cmd_t"], grid, side="left"), 0, len(ex["cmd_t"]) - 1)
            cmds = []
            for i in idx:
                kp = ex["cmd"]["kp"][i].tolist()
                if arm_kp_scale != 1.0:
                    kp = [v * arm_kp_scale if s != 12 else v for s, v in enumerate(kp)]
                cmds.append({"positions": ex["cmd"]["q"][i].tolist(), "velocities": ex["cmd"]["dq"][i].tolist(),
                             "torques": ex["cmd"]["tau"][i].tolist(), "kp": kp,
                             "kd": ex["cmd"]["kd"][i].tolist(), "modes": [int(m) for m in ex["cmd"]["mode"][i]]})
            return grid, cmds
        def run(theta, grid_, cmds_, traj_slots=None):
            """Replay with ``theta``; the simulated joint positions [steps, motors]. With ``traj_slots`` (a list of
            lowcmd motor slots), also return the commanded and simulated positions of those slots per step."""
            ap._set_joint_params({**full, **theta})  # an optimised row has no static: static = coulomb (as apply writes)
            self._reset(seed=0)
            # start where the real robot was at the first replayed step: with a window (and a joint held away from its
            # default) a reset to the default pose would make the PD drive there first and let the friction deadband
            # show up as an error that the real robot never has
            q0, dq0 = AO.real_state_at(ex, float(grid_[0]), pd_slots)
            dev = ap._device
            robot.write_joint_position_to_sim_index(position=torch.tensor([q0], dtype=torch.float32, device=dev),
                                                    joint_ids=pd_target, env_ids=ap._env_ids)
            robot.write_joint_velocity_to_sim_index(velocity=torch.tensor([dq0], dtype=torch.float32, device=dev),
                                                    joint_ids=pd_target, env_ids=ap._env_ids)
            ap.set_replay_commands(cmds_)  # after the reset: also clears the previous run's command history
            sim_q = np.zeros((len(cmds_), n_motor), dtype=np.float32)
            if traj_slots is not None:
                cmd_q = np.zeros((len(cmds_), len(traj_slots)), dtype=np.float32)
            else:
                cmd_q = None
            for k in range(len(cmds_)):
                self.controller.step()
                jpos = jpos_t[0]
                for ti, slot in zip(pd_target, pd_slots):
                    sim_q[k, slot] = float(jpos[ti])
                if cmd_q is not None:
                    for si, slot in enumerate(traj_slots):
                        cmd_q[k, si] = float(cmds_[k]["positions"][slot])
                if k == 0 and os.environ.get("ALIGN_DEBUG_INERTIA"):
                    mm0 = _t(robot.data.mass_matrix)[0].diagonal()
                    st0 = _t(robot.data.joint_stiffness)[0]
                    print(f"[align_optimize] debug inertia: torso I={float(mm0[6 + pd_target[pd_slots.index(12)]]):.5f} "
                          f"stiff={float(st0[pd_target[pd_slots.index(12)]]):.1f}", flush=True)
            return sim_q, cmd_q

        def score(theta, windows):
            """Replay each window and score the joints: duration-weighted mean of the per-window mean RMS [deg]."""
            tot = num = 0.0
            per, detail = {}, {}
            for w in windows:
                g, c = commands(w[0], int(round((w[1] - w[0]) / step_dt)))
                sw = (max(w[0], float(ex["excite"][0])), min(w[1], float(ex["excite"][1])))
                r = AO.rms_objective(run(theta, g, c)[0], g, {**ex, "excite": sw}, joints)
                m = r["summary"]["mean_deg"]
                if m is None:
                    return None, per
                tot += m * (w[1] - w[0]); num += w[1] - w[0]
                key = f"{w[0]:.2f}-{w[1]:.2f}"
                per[key] = round(m, 4); detail[key] = r["per_joint"]
            return (tot / num if num else None), (per, detail)

        def trajectory(theta, w, slots):
            """Replay window ``w`` and return the grid and, for the lowcmd ``slots``, the commanded and simulated
            positions per step (for a per-frequency response comparison against the recorded real robot)."""
            g, c = commands(w[0], int(round((w[1] - w[0]) / step_dt)))
            sim_q, cmd_q = run(theta, g, c, traj_slots=slots)
            return g, cmd_q, sim_q[:, slots]

        def evaluate(x):
            m = score(AO.vector_to_theta(x, joints, bounds, params=params), wl)[0]
            return float(m) if m is not None else 999.0

        self.controller.set_pacing(False)
        try:
            if a.get("evaluate_only"):  # no optimisation: all-zero / the simulator's parameters / candidates
                zero = {n: {p: 0.0 for p in AO.ALL_PARAMS} for n in joints}
                cands = {"zero": zero, "current": {}}
                for name, th in (a.get("candidates") or {}).items():  # {name: {joint: {param: value}}}
                    cands[name] = th
                out = {"evaluate_only": True, "joints": joints, "windows": [list(w) for w in wl], "candidates": {}}
                # trajectory output for a per-frequency comparison: {window: lowcmd slots} to replay and return
                tw = a.get("traj_windows")
                if tw:
                    if any(len(v) != 2 for v in tw):
                        raise ApiError("INVALID_ARGUMENT", "traj_windows: [[t0, t1], …]")
                    tw = [[float(v[0]), float(v[1])] for v in tw]
                traj_slots = [pd_slots[pd_names.index(n)] for n in (a.get("traj_joints") or []) if n in pd_names]
                for name, th in cands.items():
                    m, per = score(th, wl)
                    row = {"mean_deg": None if m is None else round(m, 4),
                           "per_window": per[0], "per_joint": per[1] if len(per) > 1 else per[0]}
                    if tw and traj_slots:
                        row["trajectory"] = {}
                        for w in tw:
                            g, cq, sq = trajectory(th, w, traj_slots)
                            key = f"{w[0]:.2f}-{w[1]:.2f}"
                            row["trajectory"][key] = {"t": g.tolist(), "cmd": cq.tolist(), "sim": sq.tolist()}
                    out["candidates"][name] = row
                    print(f"[align_optimize] evaluate {name}: {m} deg over {per}", flush=True)
                return out
            zero = {n: {p: 0.0 for p in AO.ALL_PARAMS} for n in joints}
            # the identification in robots/sysid as the simulator runs it (static / viscous included)
            current = {n: dict(full[n]) if n in full else dict(zero[n]) for n in joints}
            zero_cost = score(zero, wl)[0]
            current_cost = score(current, wl)[0]
            print(f"[align_optimize] all-zero {zero_cost:.3f} deg, current sysid {current_cost:.3f} deg "
                  f"(mean RMS over {len(wl)} window(s))", flush=True)
            res = AO.differential_evolution(
                evaluate, bounds, joints, popsize=int(a.get("popsize", 8)), max_iter=int(a.get("max_iter", 10)),
                init=[zero, current], seed=int(a.get("seed", 0)), params=params,
                progress=lambda it, c, _: print(f"[align_optimize] iter {it}: mean {c:.3f} deg", flush=True))
            out = {"best": res["best"], "joints": joints, "evaluations": res["evaluations"], "history": res["history"],
                   "params": list(params), "bounds": {p: list(bounds[p]) for p in params},
                   "windows": [list(w) for w in wl], "objective": "mean joint position RMS [deg], windows weighted by duration",
                   "train": {"zero": zero_cost, "current": current_cost, "best": res["best_cost"]}}
            vl = a.get("val_window") or a.get("val_windows")
            if vl:  # held-out: windows that were not optimised
                vl = [[float(v[0]), float(v[1])] for v in ([vl] if not isinstance(vl[0], (list, tuple)) else vl)]
                out["validation"] = {"windows": [list(w) for w in vl]}
                for name, th in (("zero", zero), ("current", current), ("best", res["best"])):
                    m, per = score(th, vl)
                    out["validation"][name] = None if m is None else round(m, 4)
                    out["validation"][name + "_per_window"] = per[0]
                    out["validation"][name + "_per_joint"] = per[1] if len(per) > 1 else per[0]
            return out
        finally:  # also on an error: the simulator must go back to its own parameters and the DDS command source
            ap._set_joint_params(js)
            ap.set_replay_commands(None)
            self.controller.set_pacing(self.mode == "realtime")

    # ================================================================== state
    def _get_inertia(self, joint: str | None) -> dict:
        """The joint-space mass matrix diagonal of the named joint (its effective inertia in kg·m² for revolute)."""
        robot = self.env.scene["robot"]
        names = list(robot.data.joint_names)
        if joint and joint not in names:
            raise ApiError("INVALID_ARGUMENT", f"joint {joint!r} not in {names}")
        try:
            mm = _t(robot.data.mass_matrix)[0]  # [base_dof + n_joints, base_dof + n_joints]
        except Exception as e:
            raise ApiError("UNSUPPORTED_CAPABILITY", f"mass matrix unavailable: {e}")
        diag = mm.diagonal().tolist()
        n_joints = len(names)
        # the mass matrix's last n_joints rows/cols are the joint dofs, in joint_names order
        off = len(diag) - n_joints
        jdiag = {n: round(diag[off + i], 5) for i, n in enumerate(names)}
        stiff = _t(robot.data.joint_stiffness)[0].tolist()
        damp = _t(robot.data.joint_damping)[0].tolist()
        out = {"dof": n_joints, "base_dof": off, "diagonal": jdiag,
               "stiffness": {n: round(stiff[i], 3) for i, n in enumerate(names)},
               "damping": {n: round(damp[i], 4) for i, n in enumerate(names)}}
        if joint:
            out["joint"] = joint
            out["inertia"] = jdiag[joint]
        return out

    def _status(self) -> dict:
        return {"mode": self.mode, "paused": self.paused, "tick": self.tick, "sim_time": self._sim_time(),
                "stepping": self._step_job is not None,
                "joint_targets": self.override.overridden if self.override else None,
                "episode": {k: v for k, v in self.episode.items() if k != "started"}}

    def _terminations(self) -> dict:
        try:
            return {k: bool(v[0]) for k, v in self.env.termination_manager.get_active_iterable_terms(0)}
        except Exception:
            return {}

    def _rewards(self) -> dict:
        out = {"total": None, "terms": {}, "episode_sums": {}}
        try:
            if getattr(self.env, "reward_buf", None) is not None:
                out["total"] = _f(_t(self.env.reward_buf)[0])
            rm = self.env.reward_manager
            out["terms"] = {k: _f(v[0]) for k, v in rm.get_active_iterable_terms(0)}
            out["episode_sums"] = {k: _f(v[0]) for k, v in getattr(rm, "_episode_sums", {}).items()}
        except Exception:
            pass
        return out

    def _state(self, fields=None) -> dict:
        fields = set(fields or ("robot", "objects", "rewards", "terminations"))
        env = self.env
        out = {"status": self._status()}
        if "robot" in fields:
            d = env.scene["robot"].data
            names = list(d.joint_names)
            q, dq = _t(d.joint_pos)[0], _t(d.joint_vel)[0]
            pose = _t(d.root_link_pose_w)[0]
            pos = pose[:3] - _t(env.scene.env_origins)[0].to(pose.device)
            out["robot"] = {"joint_pos": dict(zip(names, _lst(q))), "joint_vel": dict(zip(names, _lst(dq, 4))),
                            "root_pose": {"pos": _lst(pos, 4), "quat_xyzw": _lst(pose[3:7], 5), "frame": "env"}}
        if "objects" in fields:
            out["objects"] = self._objects()
        if "cameras" in fields:
            out["cameras"] = self._cameras()
        if "scene_objects" in fields:
            out["scene_objects"] = self._scene_objects()
        if "rewards" in fields:
            out["rewards"] = self._rewards()
        if "terminations" in fields:
            term = self._terminations()
            out["terminations"] = term
            if "success" in term:
                out["success"] = term["success"]
        return out

    def _objects(self) -> dict:
        objs = {}
        try:
            st = self.env.scene.get_state(is_relative=True)
        except Exception:
            return objs
        for kind in ("rigid_object", "articulation"):
            for name, s in st.get(kind, {}).items():
                if name == "robot":
                    continue
                pose = _t(s["root_pose"])[0]
                o = {"type": kind, "pos": _lst(pose[:3], 4), "quat_xyzw": _lst(pose[3:7], 5), "frame": "env"}
                if "joint_position" in s:
                    o["joint_pos"] = _lst(_t(s["joint_position"])[0], 4)
                objs[name] = o
        return objs

    def _scene_objects(self) -> dict:
        """Movable rigid bodies of the scene that are not task assets (the props of a USD scene: goods on shelves,
        fruit in baskets, ...): {"names", "pos", "quat_xyzw"} in the env frame, read with the physics tensor API
        (valid with GPU dynamics too). Robot links, articulation links, kinematic and registered task objects are
        left out. The body list is built once (first call)."""
        import numpy as np

        if getattr(self, "_scene_view", None) is None:
            self._scene_view = self._build_scene_view()
        names, view = self._scene_view
        if view is None or not names:
            return {"names": [], "pos": [], "quat_xyzw": [], "frame": "env"}
        tr = view.get_transforms()
        tr = np.asarray(tr.numpy() if hasattr(tr, "numpy") else tr.cpu().numpy(), dtype=np.float64).reshape(-1, 7)
        origin = np.asarray(_t(self.env.scene.env_origins)[0].cpu().numpy(), dtype=np.float64)
        return {"names": names, "pos": np.round(tr[:, :3] - origin, 4).tolist(),
                "quat_xyzw": np.round(tr[:, 3:7], 4).tolist(), "frame": "env"}

    def _build_scene_view(self):
        try:
            import omni.usd
            from pxr import Usd, UsdPhysics

            env = self.env
            stage = omni.usd.get_context().get_stage()
            root = stage.GetPrimAtPath("/World/envs/env_0")
            if not root:
                return [], None
            skip = []  # the robot and the registered task assets (reported as "objects")
            for group in (getattr(env.scene, "articulations", {}), getattr(env.scene, "rigid_objects", {})):
                for asset in group.values():
                    skip.append(str(asset.cfg.prim_path).replace("env_.*", "env_0").rstrip("/"))
            prims = list(Usd.PrimRange(root, Usd.TraverseInstanceProxies()))
            try:
                from tasks.common_scene.usd_scene import articulated_bodies

                arti = articulated_bodies(prims)
            except Exception:
                arti = set()
            paths = []
            for prim in prims:
                path = str(prim.GetPath())
                if (not prim.HasAPI(UsdPhysics.RigidBodyAPI) or prim.GetAttribute("physics:kinematicEnabled").Get()
                        or prim.GetAttribute("physics:rigidBodyEnabled").Get() is False or prim.GetPath() in arti
                        or any(path == k or path.startswith(k + "/") for k in skip)):
                    continue
                paths.append(path)
            if not paths:
                return [], None
            view = env.sim.physics_manager.backend.simulation_view.create_rigid_body_view(paths)
            if not view.count or view.count != len(paths):
                return [], None
            return [p[len("/World/envs/env_0/"):] for p in paths], view
        except Exception as e:  # noqa: BLE001 - another physics backend / no tensor API
            print(f"[sim_api] scene objects unavailable ({type(e).__name__}: {e})")
            return [], None

    # ROS optical frame (x right, y down, z forward) expressed in the camera frames of the other conventions (xyzw)
    _TO_ROS = {"ros": (0.0, 0.0, 0.0, 1.0), "opengl": (1.0, 0.0, 0.0, 0.0), "world": (-0.5, 0.5, -0.5, 0.5)}

    def _cameras(self) -> dict:
        """Pose of every camera NOW, in the env frame and in the robot's base (root link) frame: ROS optical
        convention (x right, y down, z forward = viewing direction), with its intrinsics. A camera mounted on a robot
        link follows that link's pose (lift, waist, arm joints); other cameras: the sensor's own pose."""
        import torch
        from isaaclab.sensors import Camera
        from isaaclab.utils.math import combine_frame_transforms, subtract_frame_transforms

        env = self.env
        robot = env.scene["robot"]
        d = robot.data
        body_names = list(d.body_names)
        body_pose = _t(d.body_link_pose_w)[0]
        root = _t(d.root_link_pose_w)[0]
        origin = _t(env.scene.env_origins)[0].to(root.device)
        out = {}
        for name, sensor in env.scene.sensors.items():
            if not isinstance(sensor, Camera):
                continue
            c = sensor.cfg
            parts = [x for x in str(c.prim_path).split("/") if x]
            link = next((x for x in reversed(parts[:-1]) if x in body_names), None)
            try:
                if link is not None:
                    bp = body_pose[body_names.index(link)]
                    off_p = torch.tensor(list(c.offset.pos), dtype=bp.dtype, device=bp.device)
                    off_q = torch.tensor(list(c.offset.rot), dtype=bp.dtype, device=bp.device)
                    to_ros = torch.tensor(self._TO_ROS.get(c.offset.convention, self._TO_ROS["ros"]), dtype=bp.dtype,
                                          device=bp.device)
                    pos, quat = combine_frame_transforms(bp[None, :3], bp[None, 3:7], off_p[None], off_q[None])
                    _, quat = combine_frame_transforms(pos, quat, torch.zeros_like(pos), to_ros[None])
                else:
                    pos, quat = _t(sensor.data.pos_w)[:1].to(root.device), _t(sensor.data.quat_w_ros)[:1].to(root.device)
                bpos, bquat = subtract_frame_transforms(root[None, :3], root[None, 3:7], pos, quat)
                cam = {"width": c.width, "height": c.height, "mounted_on": link,
                       "env": {"pos": _lst(pos[0] - origin, 5), "quat_xyzw": _lst(quat[0], 6)},
                       "base": {"pos": _lst(bpos[0], 5), "quat_xyzw": _lst(bquat[0], 6)}}
                try:
                    cam["intrinsics"] = [_lst(row, 3) for row in _t(sensor.data.intrinsic_matrices)[0]]
                except Exception:
                    pass
                out[name] = cam
            except Exception as e:  # noqa: BLE001
                out[name] = {"error": f"{type(e).__name__}: {e}"}
        return out

    def _episode_info(self) -> dict:
        r = self._rewards()
        info = {k: v for k, v in self.episode.items()}
        info.update(steps=self.tick - self.episode["start_tick"], reward_episode_sums=r["episode_sums"],
                    reproducibility=self.manifest["reproducibility"])
        return info

    # ================================================================== manifest (from the running config)
    def _build_manifest(self) -> dict:
        env, args = self.env, self.args
        robot = env.scene["robot"]
        d = robot.data
        names = list(d.joint_names)
        lim = _t(d.soft_joint_pos_limits)[0]
        default = _t(d.default_joint_pos)[0]
        joints = {n: {"index": i, "limits": [_f(lim[i, 0], 4), _f(lim[i, 1], 4)], "default": _f(default[i], 4),
                      "unit": "rad_or_m"} for i, n in enumerate(names)}
        actions = []
        for tname in env.action_manager.active_terms:
            term = env.action_manager.get_term(tname)
            entry = {"name": tname, "type": type(term).__name__, "dim": int(term.action_dim)}
            jn = getattr(term, "_joint_names", None)
            if jn is not None:
                entry["joints"] = list(jn)
            actions.append(entry)
        cameras = {}
        try:
            from isaaclab.sensors import Camera

            for name, sensor in env.scene.sensors.items():
                if not isinstance(sensor, Camera):
                    continue
                c = sensor.cfg
                cam = {"width": c.width, "height": c.height, "prim_path": c.prim_path,
                       "offset": {"pos": list(c.offset.pos), "quat_xyzw": list(c.offset.rot),
                                  "convention": c.offset.convention}}
                try:
                    cam["intrinsics"] = [_lst(row, 3) for row in _t(sensor.data.intrinsic_matrices)[0]]
                except Exception:
                    pass
                cameras[name] = cam
        except Exception:
            pass
        return {
            "schema_version": "1.0",
            "backend": "isaac_lab",
            "task": args.task,
            "robot_type": args.robot_type,
            "end_effector_dds": [f for f in ("dex1", "dex3", "inspire", "linkerhand") if getattr(args, f"enable_{f}_dds", False)],
            "dds_domain": 1,
            "units": {"position": "m", "angle": "rad", "time": "s", "quaternion": "xyzw", "frames": "env (task origin)"},
            "timing": {"step_dt": float(env.step_dt), "physics_dt": float(env.physics_dt),
                       "decimation": int(env.cfg.decimation), "step_hz": int(args.step_hz)},
            "joints": joints,
            "actions": actions,
            "joint_targets": {"supported": self.override is not None,
                              "joints": self.override.joint_names if self.override else []},
            "cameras": cameras,
            "rewards": list(env.reward_manager.active_terms) if hasattr(env, "reward_manager") else [],
            "terminations": list(env.termination_manager.active_terms) if hasattr(env, "termination_manager") else [],
            "objects": sorted(self._objects()),
            "modes": list(MODES),
            "commands": ["ping", "manifest", "get_status", "get_state", "pause", "resume", "set_mode", "step",
                         "set_joint_targets", "clear_joint_targets", "reset", "get_episode"],
            "errors": list(ERRORS),
            "reproducibility": self._repro(),
        }

    def _repro(self) -> dict:
        root = os.environ.get("PROJECT_ROOT") or os.getcwd()

        def git(*a):
            try:
                return subprocess.run(["git", *a], cwd=root, capture_output=True, text=True, timeout=5).stdout.strip()
            except Exception:
                return None

        try:
            from importlib.metadata import version

            il = version("isaaclab")
        except Exception:
            il = None
        return {"git_commit": git("rev-parse", "HEAD"), "git_dirty": bool(git("status", "--porcelain")),
                "isaaclab": il, "torch": torch.__version__, "device": str(self.env.device),
                "seed_at_start": int(getattr(self.args, "seed", 0)),
                "note": "the same seed does not guarantee bit-identical physics (PhysX / GPU); compare within a "
                        "tolerance on the same machine and settings"}


_PENDING = object()
