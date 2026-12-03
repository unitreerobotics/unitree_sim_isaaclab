"""Vendored from g1d_scene_starter/g1d_deploy/bimanual_policy.py (2026-11-24; see arm_reach/__init__.py). Changes:
imports (arm_reach.core), network back ends (load(backend=...)), the URDF of the active robot spec by default.

G1-D TWO-ARM policy package (2026-11-19): robot state + two TCP goals + perceived obstacles in, 14 arm joint
targets out. Pure torch, no simulator, NO inverse kinematics. The same object runs in the MuJoCo test bench and on
the robot (g1d_deploy/robot_io.py: one I/O interface, two back ends).

    pol = G1DBimanualPolicy.load("<run>/deploy_bimanual")   # actor.pt + config_net.pt + deploy_config.json
    targets = pol.step(motor_q, motor_dq, lift, grippers, goals, obstacles)     # call every cfg.policy_dt

Inputs (numpy or torch):
  motor_q, motor_dq [>=29]  rt/lowstate slots (12 waist yaw, 14 waist pitch - the caller copies rt/waistpitchstate
                            there -, 15..21 left arm, 22..28 right arm)
  lift              [2]     lift height [m] and speed [m/s]
  grippers          [2]     opening of the right / left Dex1, 0 closed .. 1 open
  goals             [2,7]   TCP goal of the right / left arm in the BASE frame (URDF root): x y z, qx qy qz qw.
                            A row of NaN (or None for the whole argument): that arm HOLDS the pose it has when the
                            hold starts. TCP = grasp centre between the finger pads, x = approach axis
  obstacles         [K,11]  perceived boxes, base frame: centre xyz, quat xyzw, full size xyz, active (0/1); raw
                            measurements (inflated here as in training). K <= cfg.num_obstacle_slots
Output: [14] joint position targets, right arm (slots 22..28) then left arm (slots 15..21), for cfg.kp / cfg.kd.

Per step, exactly as the training environment g1d_bimanual (scripts/export_deploy_bimanual.py proves it step by
step): FK of both arms -> goals / obstacles in the torso frame -> per-arm observation block in the right-arm
convention (the left arm is mirrored: one network for both arms) -> actor -> safety layer (perceived obstacles, body,
the other arm; lead configurations; executable-velocity box) -> jerk-limited command filter -> targets.
At every new goal of an arm: ONE forward pass of the learned goal-configuration predictor
(g1d_scene_core/config_net.py) gives that arm's goal configuration, a policy input. No iterative IK anywhere.
"""
from __future__ import annotations

import json
import os

import numpy as np
import torch

from arm_reach.core.arm_geometry import grip_to_q, LIFT_JOINTS, WAIST_PITCH_JOINT, WAIST_YAW_JOINT
from arm_reach.core.bimanual import (MIRROR_JOINT_SIGN, TwoArmGeometry, arm_arm_clearance, hand_pose_of_tool, mirror_joints, mirror_rot,
                                     mirror_vec, sphere_jac_and_lead)
from arm_reach.core.cbf import cbf_project_box
from arm_reach.core.command_filter import JointCommandFilter, _v_envelope
from arm_reach.core.config_net import load_config_net
from arm_reach.core.kinematics import matrix_to_quat_xyzw, matrix_to_rot6d, rotation_error
from arm_reach.core.obb import quat_xyzw_to_matrix, sphere_obb_clearance_rot

RIGHT_ARM_SLOTS = tuple(range(22, 29))
LEFT_ARM_SLOTS = tuple(range(15, 22))
ARM_SLOTS = (RIGHT_ARM_SLOTS, LEFT_ARM_SLOTS)  # arm index 0 = right, 1 = left (as in training)
WAIST_YAW_SLOT, WAIST_PITCH_SLOT = 12, 14


class BimanualDeployConfig:
    def __init__(self, raw: dict):
        self.raw = raw

    def __getattr__(self, k):
        try:
            return self.raw[k]
        except KeyError as e:
            raise AttributeError(k) from e

    @classmethod
    def load(cls, path: str) -> "BimanualDeployConfig":
        return cls(json.load(open(path)))


def robot_model_key() -> str:
    """Fingerprint of the collision model (body boxes, arm spheres incl. self_check) in robots/<robot>.yaml. The
    package builds its geometry from the repository at load time, so a package must be run with the model it was
    trained with (stored by scripts/export_deploy_bimanual.py)."""
    import hashlib
    from dataclasses import asdict

    from arm_reach.core.arm_geometry import BODY_BOXES, RIGHT_ARM_SPHERES
    txt = json.dumps([[asdict(b) for b in BODY_BOXES], [asdict(x) for x in RIGHT_ARM_SPHERES]], sort_keys=True)
    return hashlib.md5(txt.encode()).hexdigest()


def _optimize_actor(actor, obs_dim: int):
    """torch.jit.freeze + optimize_for_inference of the exported actor (2026-11-20, Jetson Orin, torch 2.7.1 CPU:
    5.2 ms -> 1.1 ms per call; x86 unchanged). Kept only if it reproduces the original on random observations
    within 1e-5 relative to the output size (oneDNN sums in another order); G1D_NO_TRACE=1 keeps the original."""
    if os.environ.get("G1D_NO_TRACE", "0") == "1":
        return actor
    try:
        opt = torch.jit.optimize_for_inference(torch.jit.freeze(actor))
        x = torch.randn(16, obs_dim, generator=torch.Generator().manual_seed(0)) * 3
        with torch.no_grad():
            ref = actor(x)
            d = float((opt(x) - ref).abs().max()) / max(1.0, float(ref.abs().max()))  # relative to the output size
    except Exception as e:  # noqa: BLE001
        import warnings
        warnings.warn(f"actor not optimized ({e!r:.120}) - original TorchScript")
        return actor
    if d > 1e-5:
        import warnings
        warnings.warn(f"optimized actor differs by {d:.2e} (relative) - original TorchScript")
        return actor
    return opt


def _optimize_net(net):
    """Goal-configuration predictor as frozen / optimized TorchScript for 2-row input (2026-11-20, Jetson Orin:
    ~13 ms per eager call); kept only if it matches the module within 1e-5 relative, else the module."""
    if os.environ.get("G1D_NO_TRACE", "0") == "1":
        return net
    x = torch.randn(2, 19, generator=torch.Generator().manual_seed(0))
    try:
        with torch.no_grad():
            opt = torch.jit.optimize_for_inference(torch.jit.freeze(torch.jit.trace(net.eval(), x, check_trace=False)))
            ok = True
            for k in range(3):
                xk = torch.randn(2, 19, generator=torch.Generator().manual_seed(k + 1))
                ref = net(xk)
                ok &= float((opt(xk) - ref).abs().max()) / max(1.0, float(ref.abs().max())) <= 1e-5
    except Exception as e:  # noqa: BLE001
        import warnings
        warnings.warn(f"config net not optimized ({e!r:.120})")
        return net
    if not ok:
        import warnings
        warnings.warn("optimized config net differs - module")
        return net
    return opt


def parse_tool_spec(spec: str | None) -> list:
    """'x,y,z[,rx,ry,rz]' = the RIGHT arm's tool relative to its default TCP (m; rotation vector in deg) in the default
    TCP frame, the left arm gets the mirror image; 'R|L' sets the arms separately (each in the right-arm convention,
    i.e. L is mirrored too); None / '' = default TCP. Returns the actual per-arm deltas [(pos [3], rot [3,3])] (numpy)."""
    from arm_reach.core.kinematics import axis_angle_to_matrix

    def one(s):
        v = [float(x) for x in s.split(",")]
        if len(v) not in (3, 6):
            raise ValueError(f"tool '{s}': expected x,y,z or x,y,z,rx,ry,rz")
        v += [0.0] * (6 - len(v))
        rv = torch.tensor(np.radians(v[3:6]), dtype=torch.float32)
        ang = rv.norm()
        dR = axis_angle_to_matrix(rv / ang.clamp_min(1e-9), ang[None])[0] if float(ang) > 0 else torch.eye(3)
        return torch.tensor(v[:3], dtype=torch.float32), dR

    parts = (spec or "").split("|")
    right = one(parts[0]) if parts[0].strip() else (torch.zeros(3), torch.eye(3))
    left_r = one(parts[1]) if len(parts) > 1 and parts[1].strip() else right
    return [(right[0].numpy(), right[1].numpy()), (mirror_vec(left_r[0]).numpy(), mirror_rot(left_r[1]).numpy())]


def deploy_blockers(raw: dict) -> list[str]:
    """Reasons a two-arm model may not be deployed (empty: fine)."""
    need = []
    cb = raw.get("cbf", {})
    if float(cb.get("goal_margin_min", 0.0)) > 0.0:
        need.append("goal-adaptive safety margin (needs an IK goal configuration) - removed variant")
    if not cb.get("box", True) or float(cb.get("slow_k", 0.0)) > 0.0:
        need.append("CBF variant without the velocity box / with the surface speed limit - removed (2026-11-24)")
    if raw.get("hint_source") != "config_net":
        need.append("the per-arm goal configuration must come from the learned predictor (flag cfgnet), not from IK")
    return need


class G1DBimanualPolicy:
    def __init__(self, actor: torch.nn.Module, cfg: BimanualDeployConfig, config_net: torch.nn.Module,
                 urdf_path: str | None = None):
        self.cfg = c = cfg
        key = c.raw.get("robot_model_md5")
        if key is not None and key != robot_model_key():
            raise RuntimeError("this package was trained with another collision model (robots/*.yaml body boxes / "
                               "spheres changed since the export): re-export or check out the matching model")
        if key is None:
            import warnings
            warnings.warn("deploy package without robot_model_md5 (exported before 2026-11-19): the collision model "
                          "of the repository is used unchecked")
        need = deploy_blockers(c.raw)
        if need:
            raise ValueError("not deployable (no IK on the robot): " + "; ".join(need))
        self.actor = actor.eval()
        self.net = config_net.eval()
        # arm_reach.backends nets (ONNX Runtime / TensorRT / TorchScript) are used as they are
        self._net_fast = self.net if getattr(self.net, "is_backend", False) else _optimize_net(self.net)
        self.geo = TwoArmGeometry(urdf_path or c.urdf_path, "cpu")
        if self.geo.r.num_spheres != c.num_spheres:
            raise ValueError(f"sphere model has {self.geo.r.num_spheres} spheres, trained with {c.num_spheres}")
        names = self.geo.joint_names
        self._i_lift = [names.index(j) for j in LIFT_JOINTS]
        self._i_pitch, self._i_yaw = names.index(WAIST_PITCH_JOINT), names.index(WAIST_YAW_JOINT)
        # other measured joints that move body boxes (robots/<name>.yaml dds.extra_joint_slots, e.g. the R1-D head:
        # head_pitch_joint 29, head_yaw_joint 30): their lowstate slot -> FK joint (2026-11-23: the R1-D package kept
        # the head at 0 while the simulator / robot pitch it -> different head-box clearances)
        from arm_reach.core.robot_spec import SPEC as _SPEC
        self._extra = [(int(slot), names.index(j)) for j, slot in (_SPEC.dds.get("extra_joint_slots") or {}).items()]
        f, dt = c.filter, c.policy_dt
        self.dt = dt
        self.filter = JointCommandFilter(torch.tensor(f["lo"]).reshape(1, 14), torch.tensor(f["hi"]).reshape(1, 14),
                                         v_max=f["max_speed"] * dt, a_max=f["max_acc"] * dt**2,
                                         j_max=f["max_jerk"] * dt**3, alpha1=f["alpha1"], alpha2=f["alpha2"])
        self.sign = torch.cat((torch.ones(7), torch.tensor(MIRROR_JOINT_SIGN))).reshape(1, 14)
        self._ar7 = torch.arange(7)
        if not torch.equal(self.geo.r.body_size, self.geo.l.body_size):
            raise ValueError("left / right body boxes differ")
        self._body_size = self.geo.r.body_size[None]  # [1,B,3]
        self._body_act = torch.ones(1, self.geo.r.num_body_boxes, dtype=torch.bool)
        self._vec = torch.tensor([1.0, -1.0, 1.0])
        self.reset()

    @classmethod
    def load(cls, deploy_dir: str, urdf_path: str | None = None, backend: str = "torch", **backend_kw) -> "G1DBimanualPolicy":
        """backend: torch (TorchScript, as exported) | onnx (ONNX Runtime) | trt (TensorRT), arm_reach/backends.py.
        urdf_path: None = the active robot spec's URDF (arm_reach/robots/<ARM_ROBOT>.yaml), not the training
        machine's path stored in deploy_config.json."""
        from arm_reach.core.robot_spec import SPEC

        cfg = BimanualDeployConfig.load(os.path.join(deploy_dir, "deploy_config.json"))
        if backend == "torch":
            actor = torch.jit.load(os.path.join(deploy_dir, "actor.pt"), map_location="cpu").eval()
            actor = _optimize_actor(actor, int(cfg.obs_dim))
            net = load_config_net(os.path.join(deploy_dir, cfg.config_net), "cpu")
        else:
            from arm_reach.backends import load_net

            actor = load_net(deploy_dir, "actor", backend, **backend_kw)
            net = load_net(deploy_dir, "config_net", backend, **backend_kw)
        return cls(actor, cfg, net, urdf_path or SPEC.urdf)

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        """Forget the motion state: the filter restarts at the measured position at the next step, the observation
        histories are refilled, the goals are processed again (as after an episode reset in training)."""
        self._started = False
        self.hist = None
        self.goal_key = [None, None]
        if not hasattr(self, "tool_dp"):  # random-TCP packages: tool deltas survive reset (set_tool)
            self.tool_dp, self.tool_dR = torch.zeros(1, 2, 3), torch.eye(3).repeat(1, 2, 1, 1)
        self.goal_pos_b = torch.zeros(1, 2, 3)
        self.goal_rot_b = torch.eye(3).repeat(1, 2, 1, 1)
        self.q_hint = torch.zeros(1, 2, 7)
        self.last_info: dict = {}

    def set_tool(self, arm: int, pos=(0.0, 0.0, 0.0), rot=None) -> None:
        """Tool frame (commanded TCP) of arm 0 = right / 1 = left relative to its default TCP, in that arm's default
        TCP frame: position [3] m, rotation [3,3] (None: identity). Packages trained with flag "tool" only (others
        accept the default TCP only). The arm's goal configuration is recomputed at the next step."""
        dp = torch.as_tensor(np.asarray(pos, dtype=np.float32)).reshape(3)
        dR = torch.eye(3) if rot is None else torch.as_tensor(np.asarray(rot, dtype=np.float32)).reshape(3, 3)
        if not self.cfg.raw.get("tool_random", False) and (dp.abs().max() > 0 or (dR - torch.eye(3)).abs().max() > 1e-6):
            raise ValueError("this package was trained with the default TCP only (no flag tool)")
        self.tool_dp[0, arm], self.tool_dR[0, arm] = dp, dR
        self.goal_key[arm] = None

    def set_tool_spec(self, spec: str | None) -> list:
        """Fixed tool (TCP) of a task as text (see parse_tool_spec); stays until changed (reset() keeps it).
        Returns the actual per-arm (pos [3], rot [3,3]) as numpy."""
        tools = parse_tool_spec(spec)
        for arm, (dp, dR) in enumerate(tools):
            self.set_tool(arm, dp, dR)
        return tools

    def _tool_input(self) -> torch.Tensor:
        """[1,2,9] policy input of the tool deltas in the right-arm convention (left arm mirrored)."""
        from arm_reach.core.bimanual import tool_obs

        dp = torch.stack((self.tool_dp[:, 0], mirror_vec(self.tool_dp[:, 1])), 1)
        dR = torch.stack((self.tool_dR[:, 0], mirror_rot(self.tool_dR[:, 1])), 1)
        return tool_obs(dp, dR)

    def set_filter_state(self, u, v, acc, target) -> None:
        """Teacher forcing (equivalence check) / restart from a known state. Each [14]."""
        f = self.filter
        f.u, f.v, f.acc, f.target = (torch.as_tensor(x, dtype=torch.float32).reshape(1, 14).clone() for x in (u, v, acc, target))
        self._started = True

    # ------------------------------------------------------------------ mirror map (left arm -> right convention)
    def _mv(self, x, i):
        return x * self._vec if i == 1 else x

    def _max(self, x, i):
        return -x * self._vec if i == 1 else x

    def _mr(self, x, i):
        return x * self._vec[:, None] * self._vec[None, :] if i == 1 else x

    def _mq(self, x, i):
        return x * self.sign[:, 7:] if i == 1 else x

    # ------------------------------------------------------------------ geometry
    def _q_full(self, q_arm: torch.Tensor, motor_q, lift, grip) -> torch.Tensor:
        """Joint vector of the whole robot in the model's order. q_arm [1,2,7], grip [2] openings 0..1."""
        g = self.geo
        qf = torch.zeros(1, len(g.joint_names))
        qf[:, g.r.arm_joint_idx], qf[:, g.l.arm_joint_idx] = q_arm[:, 0], q_arm[:, 1]
        qf[:, self._i_lift[0]] = qf[:, self._i_lift[1]] = lift[0] / 2
        for slot, j in self._extra:
            qf[:, j] = motor_q[slot]
        qf[:, self._i_pitch], qf[:, self._i_yaw] = motor_q[WAIST_PITCH_SLOT], motor_q[WAIST_YAW_SLOT]
        for a in range(2):
            qf[:, g.grip_idx[a]] = grip_to_q(grip[a])
        return qf

    @staticmethod
    def _tcp_rows(fp, fr, tp, tr) -> list:
        """[[x y z qx qy qz qw] right, left] of the TCP frames in the base frame (arm_reach addition)."""
        rows = []
        for a in range(2):
            p_b = fp + (fr @ tp[:, a, :, None])[..., 0]
            q_b = matrix_to_quat_xyzw(fr @ tr[:, a])
            rows.append([round(float(v), 5) for v in torch.cat((p_b[0], q_b.reshape(-1, 4)[0]))])
        return rows

    def tcp_pose(self, motor_q, lift, grippers) -> list:
        """TCP poses (commanded frames incl. the tool) of the right / left arm in the base frame for a measured state,
        without stepping the policy: [[x y z qx qy qz qw], [...]] (arm_reach addition)."""
        f32 = lambda x: torch.as_tensor(np.asarray(x, dtype=np.float32))  # noqa: E731
        mq = f32(motor_q).reshape(-1)
        lift, grip = f32(lift).reshape(-1), f32(grippers).reshape(-1).clamp(0.0, 1.0)
        q = torch.stack([mq[list(s)] for s in ARM_SLOTS])[None]
        qf = self._q_full(q, mq, lift, grip)
        (fp, fr, tcpr, trr, *_), (_, _, tcpl, trl, *_) = (m.forward_raw(qf) for m in self.geo.models)
        tp = torch.stack((tcpr, tcpl), 1)
        tr = torch.stack((trr, trl), 1)
        tp = tp + (tr @ self.tool_dp[..., None])[..., 0]
        tr = tr @ self.tool_dR
        return self._tcp_rows(fp, fr, tp, tr)

    def _pad_obstacles(self, obstacles: torch.Tensor) -> torch.Tensor:
        """[K',11] perceived boxes -> the trained number of slots [1,K,11] (unused: inactive)."""
        k = self.cfg.num_obstacle_slots
        ob = torch.zeros(1, k, 11)
        ob[..., 6] = 1.0
        n = min(obstacles.shape[0], k)
        ob[0, :n] = obstacles[:n]
        return ob

    def _perceived(self, fp, fr, ob: torch.Tensor):
        rt = fr.transpose(-1, -2)
        pp = (rt[:, None] @ (ob[..., 0:3] - fp[:, None])[..., None])[..., 0]
        qn = ob[..., 3:7] / ob[..., 3:7].norm(dim=-1, keepdim=True).clamp_min(1e-9)
        prot = rt[:, None] @ quat_xyzw_to_matrix(qn)  # [1,K,3,3] (training: as quaternion, same boxes)
        return pp, prot, ob[..., 7:10] + 2 * self.cfg.perc_inflate, ob[..., 10] > 0.5

    def _predict_input(self, a: int, q_arm, goal_p_t, goal_r_t, lift, pitch, yaw) -> torch.Tensor:
        """Predictor input [1,19] of arm a for its goal (torso frame); the left arm in the right-arm convention."""
        lp = torch.tensor([[float(lift), float(pitch)]])
        if a == 1:
            return torch.cat((mirror_joints(q_arm), mirror_vec(goal_p_t), matrix_to_rot6d(mirror_rot(goal_r_t)), lp,
                              torch.tensor([[-float(yaw)]])), -1)
        return torch.cat((q_arm, goal_p_t, matrix_to_rot6d(goal_r_t), lp, torch.tensor([[float(yaw)]])), -1)

    def _predict2(self, x2: torch.Tensor) -> torch.Tensor:
        """Predictor on exactly 2 rows [2,19] (fixed shape: frozen / optimized TorchScript, see _optimize_net)."""
        return self._net_fast(x2)

    def force_goal(self, goal_pos_b, goal_rot_b, q_hint=None, goal_keys=None) -> None:
        """Teacher forcing (equivalence check): goals [2,3] / [2,3,3] (base frame) and goal configurations [2,7]."""
        self.goal_pos_b = torch.as_tensor(goal_pos_b, dtype=torch.float32).reshape(1, 2, 3).clone()
        self.goal_rot_b = torch.as_tensor(goal_rot_b, dtype=torch.float32).reshape(1, 2, 3, 3).clone()
        if q_hint is not None:
            self.q_hint = torch.as_tensor(q_hint, dtype=torch.float32).reshape(1, 2, 7).clone()
        if goal_keys is not None:
            self.goal_key = list(goal_keys)

    def _lead_q(self, q_full, q_now) -> list:
        """CBF lead configurations (now / filter target, one step + stopping distance ahead), full joint vectors."""
        c, geo, f = self.cfg.cbf, self.geo, self.filter
        lead_q = []
        if c["enabled"] and c["lead"]:
            ahead = c["lead_steps"] * f.v + f.v * f.v.abs() / (2.0 * f.a_max)
            for ref in (q_now, f.target):
                ql = torch.minimum(torch.maximum(ref + ahead, f.lo), f.hi)
                qf = q_full.clone()
                qf[:, geo.r.arm_joint_idx], qf[:, geo.l.arm_joint_idx] = ql[:, :7], ql[:, 7:]
                lead_q.append(qf)
        return lead_q

    def _clear(self, cen, rad, bpos, brot, mask, boxes):
        """Obstacle and self clearances of M sphere sets in ONE clearance call (2026-11-20; same values as
        G1DArmModel.clearances per set). cen [M,S,3], rad [M,S], bpos [M,B,3] / brot [M,B,3,3] body boxes,
        mask [M,S,B] self_mask; boxes: perceived obstacles (pos, rot, size, active) [1,K,..]. Returns [M,S] obstacle
        clearance, [M,S,3] its normal, [M,S] self clearance, [M,S,3] its normal."""
        m = cen.shape[0]
        bp, br, bs, ba = boxes
        k = bp.shape[1]
        size = torch.cat((bs.expand(m, -1, -1), self._body_size.expand(m, -1, -1)), 1)
        act = torch.cat((ba.expand(m, -1), self._body_act.expand(m, -1)), 1)
        d, nrm = sphere_obb_clearance_rot(cen, rad, torch.cat((bp.expand(m, -1, -1), bpos), 1),
                                          torch.cat((br.expand(m, -1, -1, -1), brot), 1), size, act,
                                          self.cfg.inactive_distance)
        oc, ko = d[:, :, :k].min(dim=-1)
        on = torch.gather(nrm[:, :, :k], 2, ko[..., None, None].expand(-1, -1, 1, 3))[:, :, 0]
        ds = torch.where(mask, d[:, :, k:], torch.full_like(d[:, :, k:], self.cfg.inactive_distance))
        sc, kb = ds.min(dim=-1)
        sn = torch.gather(nrm[:, :, k:], 2, kb[..., None, None].expand(-1, -1, 1, 3))[:, :, 0]
        return oc, on, sc, sn

    # ------------------------------------------------------------------ safety layer (as g1d_bimanual.actions._cbf)
    def _cbf_constraints(self, jacs, lead_cr, lead_clear, pc, pn, sc, sn, ac, an, nl: int):
        """CBF rows of both arms, worst case over now and the lead configurations: clear [2,3S], normal [2,3S,3],
        jac [2,3S,3,7] (obstacles | body | other arm). Independent of the action. lead_cr: per arm (centers [L,S,3],
        radii [L,S]) of the L lead configurations; lead_clear: _clear of the leads, rows (arm 0: leads, arm 1)."""
        c = self.cfg.cbf
        margin = torch.full_like(pc, c["margin"])
        aa_c, aa_n = ac, an
        if nl:
            da, na, db, nb = arm_arm_clearance(lead_cr[0][0], lead_cr[0][1], lead_cr[1][0], lead_cr[1][1])  # [L,S]
            for k in range(nl):  # in order, strict '<' (ties keep the earlier one), as the training code
                dd, nn = torch.stack((da[k:k + 1], db[k:k + 1]), 1), torch.stack((na[k:k + 1], nb[k:k + 1]), 1)
                use = dd < aa_c
                aa_c, aa_n = torch.where(use, dd, aa_c), torch.where(use[..., None], nn, aa_n)
            loc, lon, lsc, lsn = lead_clear
        clears, normals = [], []
        for i in range(2):
            oc, on, s_c, s_n = pc[:, i], pn[:, i], sc[:, i], sn[:, i]
            for k in range(nl):
                r = i * nl + k
                u = loc[r:r + 1] < oc
                oc, on = torch.where(u, loc[r:r + 1], oc), torch.where(u[..., None], lon[r:r + 1], on)
                u = lsc[r:r + 1] < s_c
                s_c, s_n = torch.where(u, lsc[r:r + 1], s_c), torch.where(u[..., None], lsn[r:r + 1], s_n)
            clears.append(torch.cat((oc - margin[:, i], s_c - c["self_margin"], 0.5 * (aa_c[:, i] - c["arm_margin"])), 1))
            normals.append(torch.cat((on, s_n, aa_n[:, i]), 1))
        jac2 = torch.cat(jacs)  # [2,S,3,7]
        return torch.cat(clears), torch.cat(normals), torch.cat((jac2, jac2, jac2), 1)

    def _project(self, a, jac, clear, normal, target):
        """Safe action [1,14] (normalized) for the policy action a [1,14] (joint convention); both arms as two rows of
        one projection (row-independent). target: filter target [1,14] (joint-limit box)."""
        c, f = self.cfg.cbf, self.filter
        ms = self.cfg.filter["max_speed"]
        a2 = a.reshape(2, 7) * ms
        ub = (_v_envelope(f.hi - target, f.a_max, f.j_max) / f.v_max).clamp(max=1.0).reshape(2, 7)
        lb = -(_v_envelope(target - f.lo, f.a_max, f.j_max) / f.v_max).clamp(max=1.0).reshape(2, 7)
        qd = cbf_project_box(a2, jac, clear, normal, lb * ms, ub * ms, 0.0, c["alpha"], c["active_dist"],
                             iters=c["iters"])
        return torch.clamp(qd / ms, -1.0, 1.0).reshape(1, 14)

    # ------------------------------------------------------------------ geometry block (pure tensor function)
    def _geometry(self, qf, ob, leads):
        """Everything geometric of one step that does not depend on the action. qf [1,J], ob [1,K,11] padded
        perceived boxes, leads: tuple of lead joint vectors [1,J]. Flat tuple of tensors (traceable).
        Per arm ONE FK of 8 + L rows: now, the 7 arm joints + eps (finite-difference sphere Jacobian, as
        g1d_scene_core.bimanual.sphere_jac_and_lead), the L lead configurations."""
        eps, nl = 1e-3, len(leads)
        geos = []
        for mod in self.geo.models:
            qs = qf.repeat(8 + nl, 1)
            qs[1 + self._ar7, mod.arm_joint_idx] += eps
            for k, ql in enumerate(leads):
                qs[8 + k] = ql[0]
            geos.append(mod.forward_raw(qs))  # fp, fr, tcp, tr, sph, bpos, brot, g, radii; rows as above
        (fp, fr, tcpr, trr, cr, bpr, brr, grav, rr), (_, _, tcpl, trl, cl, bpl, brl, _, rl) = geos
        jacs = [((c[1:8] - c[:1]) / eps).permute(1, 2, 0)[None] for c in (cr, cl)]  # [1,S,3,7]
        fp, fr = fp[:1], fr[:1]
        boxes = self._perceived(fp, fr, ob)
        # now (row 0) of both arms and the leads of both arms: one clearance call
        sel = [0] + [8 + k for k in range(nl)]
        cen = torch.cat((cr[sel], cl[sel]))
        oc_all, on_all, sc_all, sn_all = self._clear(cen, torch.cat((rr[sel], rl[sel])), torch.cat((bpr[sel], bpl[sel])),
                                                     torch.cat((brr[sel], brl[sel])), self._mask_rows(1 + nl), boxes)
        now = [0, 1 + nl]  # rows of "now" (right, left)
        pc, pn, sc, sn = oc_all[now][None], on_all[now][None], sc_all[now][None], sn_all[now][None]  # [1,2,S(,3)]
        lead_rows = [1 + k for k in range(nl)] + [2 + nl + k for k in range(nl)]
        lead_clear = (oc_all[lead_rows], on_all[lead_rows], sc_all[lead_rows], sn_all[lead_rows])
        da, na, db, nb = arm_arm_clearance(cr[:1], rr[:1], cl[:1], rl[:1])
        ac, an = torch.stack((da, db), 1), torch.stack((na, nb), 1)
        clear, normal, jac = self._cbf_constraints(jacs, ((cr[8:], rr[8:]), (cl[8:], rl[8:])), lead_clear,
                                                   pc, pn, sc, sn, ac, an, nl)
        tp = torch.stack((tcpr[:1], tcpl[:1]), 1)  # [1,2,3] torso frame
        tr = torch.stack((trr[:1], trl[:1]), 1)
        return fp, fr, tp, tr, grav[:1], pc, pn, sc, sn, ac, an, clear, normal, jac

    def _mask_rows(self, n_per_arm: int) -> torch.Tensor:
        """self_mask of [right x n, left x n] rows [2n,S,B] (cached)."""
        key = ("mask", n_per_arm)
        if key not in self.__dict__.setdefault("_const", {}):
            r, l = self.geo.r.self_mask, self.geo.l.self_mask
            self._const[key] = torch.cat((r[None].expand(n_per_arm, -1, -1), l[None].expand(n_per_arm, -1, -1)))
        return self._const[key]

    def _call(self, name: str, fn, args: tuple):
        """fn(*args), through a TorchScript trace of fn made at the first call (the per-op Python overhead dominates
        at batch size 1: on the Jetson Orin the trace halves the time). The first 3 calls also run fn eagerly and
        compare; any difference > 1e-5 (or G1D_NO_TRACE=1) -> eager from then on."""
        st = self.__dict__.setdefault("_trace", {})
        if os.environ.get("G1D_NO_TRACE", "0") == "1" or st.get(name) == "eager":
            return fn(*args)
        if name not in st:
            import warnings
            fn(*args)  # eager once first: builds the lazy caches (FK plans, index tensors) outside the trace
            with warnings.catch_warnings(record=True) as w:
                warnings.simplefilter("always")
                tr = torch.jit.trace(fn, args, check_trace=False)
            bad = [str(x.message) for x in w if "Tracer" in type(x.message).__name__]
            if bad:
                warnings.warn(f"{name}: not traced ({bad[0][:120]}) - eager")
                st[name] = "eager"
                return fn(*args)
            st[name], st[name + "_checks"] = tr, 0
        tr = st[name]
        out = tr(*args)
        if st[name + "_checks"] < 3:
            ref = fn(*args)
            ref_t, out_t = (ref if isinstance(ref, tuple) else (ref,)), (out if isinstance(out, tuple) else (out,))
            d = max(float((x - y).abs().max()) for x, y in zip(ref_t, out_t))
            st[name + "_checks"] += 1
            if d > 1e-5:
                import warnings
                warnings.warn(f"{name}: traced result differs by {d:.2e} - eager from now on")
                st[name] = "eager"
                return ref
        return out

    # ------------------------------------------------------------------ observation block (pure tensor function)
    def _observe(self, q, dq, grip, fu, fv, facc, target, hist_dq, hist_cmd, q_hint, goal_pos_b, goal_rot_b,
                 fp, fr, tp, tr, gravity, pc, pn, sc, ac, an, tool_in, init: bool = False):
        """Observation [1,obs_dim], updated histories, distances to the goals (traceable; init: the first frame
        fills the histories, hist_dq / hist_cmd are then ignored)."""
        c = self.cfg
        rt = fr.transpose(-1, -2)
        gp = (rt[:, None] @ (goal_pos_b - fp[:, None])[..., None])[..., 0]
        grot = rt[:, None] @ goal_rot_b
        pe = gp - tp
        re = rotation_error(grot.reshape(-1, 3, 3), tr.reshape(-1, 3, 3)).reshape(1, 2, 3)
        pos_dist, rot_dist = pe.norm(dim=-1), re.norm(dim=-1)
        # ---- histories (right-like units per arm), newest last; the first frame fills them
        fl = self.filter
        tgt = target.reshape(1, 2, 7)
        err = tgt - q
        fr_dq, fr_cmd = [], []
        for i in range(2):
            sl = slice(7 * i, 7 * i + 7)
            u, v, acc = fu[:, sl] / fl.v_max, fv[:, sl] / fl.v_max, facc[:, sl] / fl.a_max
            fr_dq.append(self._mq(dq[:, i], i) * 0.1)
            fr_cmd.append(torch.cat((self._mq(u, i), self._mq(v, i), self._mq(acc, i), self._mq(err[:, i], i)), -1))
        f_dq, f_cmd = torch.stack(fr_dq, 1), torch.stack(fr_cmd, 1)  # [1,2,7], [1,2,28]
        H = c.hist
        if init:
            hist_dq, hist_cmd = f_dq[:, :, None].repeat(1, 1, H, 1), f_cmd[:, :, None].repeat(1, 1, H, 1)
        else:
            hist_dq = torch.cat((hist_dq[:, :, 1:], f_dq[:, :, None]), 2)
            hist_cmd = torch.cat((hist_cmd[:, :, 1:], f_cmd[:, :, None]), 2)
        # ---- observation: [right block | left block], both in the right-arm convention
        lo, hi = c.clearance_clip
        blocks = []
        for i in range(2):
            o = 1 - i
            hint = torch.cat((self._mq(q_hint[:, i] - q[:, i], i), torch.ones(1, 1)), -1)
            tri = self._mr(tr[:, i], i)
            pei, rei = self._mv(pe[:, i], i), self._max(re[:, i], i)
            rtt = tri.transpose(-1, -2)
            ep, er = (rtt @ pei[..., None])[..., 0], (rtt @ rei[..., None])[..., 0]
            ms = [(ep / d).clamp(-1, 1) for d in c.pos_scales] + [(er / d).clamp(-1, 1) for d in c.rot_scales]
            oc = pc[:, i]
            on = self._mv(pn[:, i], i) * (oc < hi).float()[..., None]
            aci = ac[:, i]
            ani = self._mv(an[:, i], i) * (aci < hi).float()[..., None]
            clear = torch.cat((oc.clamp(lo, hi), on.flatten(1), sc[:, i].clamp(lo, hi), aci.clamp(lo, hi), ani.flatten(1)), -1)
            other = torch.cat((self._mq(q[:, o], i), self._mq(dq[:, o], i) * 0.1, self._mv(tp[:, o], i),
                               matrix_to_rot6d(self._mr(tr[:, o], i)), self._mv(gp[:, o], i), pos_dist[:, o, None]), -1)
            blocks.append(torch.cat((
                self._mq(q[:, i], i), hist_dq[:, i].flatten(1), hist_cmd[:, i].flatten(1), grip[i].reshape(1, 1),
                self._mv(tp[:, i], i), matrix_to_rot6d(tri), self._mv(gp[:, i], i), matrix_to_rot6d(self._mr(grot[:, i], i)),
                pei, rei, self._mv(gravity, i), clear, torch.cat(ms, -1), hint, other,
                *((tool_in[:, i],) if self.cfg.raw.get("tool_random", False) else ())), -1))
        obs = torch.cat(blocks, -1)
        return obs, hist_dq, hist_cmd, pos_dist, rot_dist

    def _observe_first(self, *args):
        return self._observe(*args, init=True)

    def _observe_next(self, *args):
        return self._observe(*args, init=False)

    # ------------------------------------------------------------------ one control step
    @torch.no_grad()
    def step(self, motor_q, motor_dq, lift, grippers, goals=None, obstacles=None) -> torch.Tensor:
        c = self.cfg
        f32 = lambda x: torch.as_tensor(np.asarray(x, dtype=np.float32))  # noqa: E731
        mq, mdq = f32(motor_q).reshape(-1), f32(motor_dq).reshape(-1)
        lift, grip = f32(lift).reshape(-1), f32(grippers).reshape(-1).clamp(0.0, 1.0)
        goals = torch.full((2, 7), float("nan")) if goals is None else f32(goals).reshape(2, 7)
        obstacles = f32(obstacles).reshape(-1, 11) if obstacles is not None and np.size(obstacles) else torch.zeros(0, 11)
        q = torch.stack([mq[list(s)] for s in ARM_SLOTS])[None]  # [1,2,7]
        dq = torch.stack([mdq[list(s)] for s in ARM_SLOTS])[None]
        q_now = q.reshape(1, 14)
        fl = self.filter
        if not self._started:
            fl.reset(q_now.clone())
            self._started = True
        qf = self._q_full(q, mq, lift, grip)
        # one FK per arm: now (row 0), the 7 joint perturbations (sphere Jacobian), the CBF lead configurations;
        # clearances; CBF rows (one traced block)
        leads = tuple(self._lead_q(qf, q_now))
        fp, fr, tp, tr, gravity, pc, pn, sc, sn, ac, an, cbf_clear, cbf_normal, cbf_jac = self._call(
            "geometry", self._geometry, (qf, self._pad_obstacles(obstacles), leads))
        # random TCP: the commanded frame of each arm = default TCP o its tool delta (identity: default TCP)
        tp = tp + (tr @ self.tool_dp[..., None])[..., 0]
        tr = tr @ self.tool_dR
        rt = fr.transpose(-1, -2)
        # ---- goals (base frame); a new goal of an arm -> its goal configuration from the predictor
        self.last_info = {"new_goal": [False, False]}
        pred = []
        for a in range(2):
            ga = goals[a]
            hold = bool(torch.isnan(ga).any())
            key = "hold" if hold else tuple(np.round(ga.numpy(), 6).tolist())
            if key == self.goal_key[a]:
                continue
            if hold:  # keep the pose the arm has now
                p_b = fp + (fr @ tp[:, a, :, None])[..., 0]
                r_b = fr @ tr[:, a]
            else:
                p_b = ga[None, 0:3]
                r_b = quat_xyzw_to_matrix(ga[None, 3:7] / ga[3:7].norm())
            self.goal_pos_b[:, a], self.goal_rot_b[:, a] = p_b, r_b
            p_t = (rt @ (p_b - fp)[..., None])[..., 0]
            # the predictor knows the default TCP: tool goal -> default-TCP goal (exact, the tool is rigid)
            p_t, r_t = hand_pose_of_tool(p_t, rt @ r_b, self.tool_dp[:, a], self.tool_dR[:, a])
            pred.append((a, self._predict_input(a, q[:, a], p_t, r_t, lift[0], mq[WAIST_PITCH_SLOT], mq[WAIST_YAW_SLOT])))
            self.goal_key[a] = key
            self.last_info["new_goal"][a] = True
        if pred:  # both arms in one predictor pass (one pass per new goal; no IK)
            y = self._predict2(torch.cat([x for _, x in pred] + [pred[0][1]] * (2 - len(pred))))
            for i, (a, _) in enumerate(pred):
                self.q_hint[:, a] = mirror_joints(y[i:i + 1]) if a == 1 else y[i:i + 1]
        H = c.hist
        init = self.hist is None
        hd = torch.zeros(1, 2, H, 7) if init else self.hist["dq"]
        hc = torch.zeros(1, 2, H, 28) if init else self.hist["cmd"]
        obs, hd, hc, pos_dist, rot_dist = self._call(
            "observe_init" if init else "observe", self._observe_first if init else self._observe_next,
            (q, dq, grip, fl.u, fl.v, fl.acc, fl.target, hd, hc, self.q_hint, self.goal_pos_b, self.goal_rot_b,
             fp, fr, tp, tr, gravity, pc, pn, sc, ac, an, self._tool_input()))
        self.hist = {"dq": hd, "cmd": hc}
        if obs.shape[1] != c.obs_dim:
            raise AssertionError(f"observation {obs.shape[1]} != trained {c.obs_dim}")
        self.last_obs = obs
        a = torch.clamp(torch.as_tensor(self.actor(obs), dtype=torch.float32).reshape(1, 14), -1.0, 1.0)
        self.last_action = a
        aj = a * self.sign  # left half: mirrored -> left joint convention
        if c.cbf["enabled"]:
            safe = self._call("project", self._project, (aj, cbf_jac, cbf_clear, cbf_normal, fl.target))
            self.last_info["cbf_active"] = float((safe - aj).abs().max())
            aj = safe
        target = fl.step(aj)
        self.last_info["tcp_base"] = self._tcp_rows(fp, fr, tp, tr)  # commanded TCP frames now (arm_reach addition)
        self.last_info.update(pos_err_mm=(1000.0 * pos_dist[0]).tolist(), rot_err_deg=(57.2958 * rot_dist[0]).tolist(),
                              min_obstacle_clear=float(pc.min()), min_self_clear=float(sc.min()),
                              min_arm_clear=float(ac.min()))
        return target[0].clone()
