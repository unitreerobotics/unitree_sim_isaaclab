"""Two-arm geometry (2026-11-13 for the G1-D, docs/bimanual_plan.md; robot-generic since 2026-11-21).

* LEFT arm model: the URDF arms are mirror images (joint origins within 0.01 mm, shoulder-roll limits mirrored,
  verified 2026-11-13), the Dex1 assemblies are identical on both sides (not mirrored). The left sphere model is
  therefore derived from the right one: spheres on arm links mirrored (y -> -y in the link frame, link frames are
  mirror images), spheres on Dex1 links copied unchanged.
* Body boxes for two arms: the spec's boxes without the left-arm boxes (each arm is now modelled by its spheres).
* Arm-arm clearance: sphere-sphere distances between the two arms, per sphere of each arm, with the normal that
  pushes that sphere away from the other arm.
* Mirror map (shared policy for both arms): torso-frame vectors y -> -y, rotations M R M (M = diag(1,-1,1)), joint
  angles: pitch joints (and the elbow) keep their sign, roll / yaw joints flip. Verified numerically by
  tests/test_bimanual.py (FK of the left arm == mirror of the right arm's FK at the mirrored angles).
"""
from __future__ import annotations

import torch

from .arm_geometry import (BODY_BOXES, EE_LINKS, RIGHT_ARM_JOINTS, RIGHT_ARM_SPHERES, SPEC, TCP_OFFSET, URDF_PATH,
                           BodyBox, G1DArmModel, Sphere)

LEFT_ARM_JOINTS = tuple(j.replace("right_", "left_", 1) for j in RIGHT_ARM_JOINTS)
# sign of each arm joint under the y -> -y mirror: shoulder pitch, roll, yaw, elbow, wrist roll, pitch, yaw
# (robots/<name>.yaml mirror_joint_sign; G1-D / R1-D: 1, -1, -1, 1, -1, 1, -1 - checked by tests/test_bimanual.py)
MIRROR_JOINT_SIGN = tuple(SPEC.mirror_joint_sign)
LEFT_ARM_BOXES = tuple(SPEC.left_arm_boxes)
# end effector on the left: a mirror image of the right one (BrainCo hands) or an identical copy (Dex1)
EE_MIRRORED = bool(SPEC.ee_mirrored)
LEFT_TCP_OFFSET = (TCP_OFFSET[0], -TCP_OFFSET[1], TCP_OFFSET[2]) if EE_MIRRORED else tuple(TCP_OFFSET)


def _left_link(link: str) -> str:
    return link.replace("right_", "left_", 1)


def left_spheres(right: tuple[Sphere, ...] = RIGHT_ARM_SPHERES, urdf_path: str = URDF_PATH) -> tuple[Sphere, ...]:
    """Left sphere model from the right one. Arm links: link frames are mirror images, y -> -y in the link frame.
    A copied end effector (Dex1): centers unchanged. A mirrored end effector (BrainCo): the link frames are NOT
    mirror images in that sense (hand base rpy +-pi/2), so the center is mirrored geometrically: right sphere in the
    torso frame at q = 0, y -> -y, expressed in the left link's frame."""
    out = []
    fk = None
    for s in right:
        if s.link in EE_LINKS and EE_MIRRORED:
            if fk is None:
                from .arm_geometry import FRAME_LINK
                from .kinematics import UrdfKinematics, relative_pose
                kin = UrdfKinematics(urdf_path)
                links = sorted({x.link for x in right} | {_left_link(x.link) for x in right} | {FRAME_LINK})
                P = kin.forward(torch.zeros(1, len(kin.joint_names), dtype=torch.float64), links)
                fp, fr = P[FRAME_LINK]
                fk = {l: relative_pose(fp, fr, *P[l]) for l in links}
            pr, Rr = fk[s.link]
            pl, Rl = fk[_left_link(s.link)]
            w = pr[0] + Rr[0] @ torch.tensor(s.center, dtype=torch.float64)
            w = w * torch.tensor([1.0, -1.0, 1.0], dtype=torch.float64)
            c = tuple(float(v) for v in Rl[0].T @ (w - pl[0]))
        elif s.link in EE_LINKS:  # a copied end effector keeps its sphere centers
            c = s.center
        else:
            c = (s.center[0], -s.center[1], s.center[2])
        out.append(Sphere(_left_link(s.link), tuple(c), s.radius, s.self_check))
    return tuple(out)


def two_arm_body_boxes(boxes: tuple[BodyBox, ...] = BODY_BOXES) -> tuple[BodyBox, ...]:
    return tuple(b for b in boxes if b.name not in LEFT_ARM_BOXES)


def _mirror_order(right: G1DArmModel, left: G1DArmModel, n: int = 64) -> tuple[list[int], float]:
    """Left sphere k that is the mirror counterpart of right sphere k (the Dex1 is a copy, not a mirror image, on
    the left: its two fingers swap roles). Nearest sphere of M(right) among the left spheres over random mirrored
    configurations and gripper openings closed / half / open (one opening alone can pair the wrong finger spheres:
    at half opening the spheres of both fingers cross). Returns (order, worst max residual [m])."""
    from .arm_geometry import GRIPPER_JOINTS, grip_to_q

    g = torch.Generator().manual_seed(0)
    q = (torch.rand(n, 7, generator=g) - 0.5) * 2
    d = 0.0
    for op in (0.0, 0.5, 1.0):
        def fq(m, qa, side):
            x = m.full_q(qa.to(m.device))
            for j, v in zip(GRIPPER_JOINTS, grip_to_q(torch.tensor(op)).tolist()):
                x[:, m.joint_names.index(j.replace("right_", side + "_", 1))] = v
            return x

        gr = right.forward(fq(right, q, "right"))
        gl = left.forward(fq(left, mirror_joints(q), "left"))
        dd = (mirror_vec(gr.sphere_centers)[:, :, None] - gl.sphere_centers[:, None]).norm(dim=-1).amax(0)
        d = torch.maximum(torch.as_tensor(d), dd)
    order = d.argmin(1)
    return order.tolist(), float(d.min(1).values.max())


def build_arm_models(urdf_path: str = URDF_PATH, device: str | torch.device = "cpu"):
    """(right model, left model): same URDF, same body boxes (without the left-arm boxes). The left spheres are
    ordered so that left sphere k is the mirror image of right sphere k (per-sphere observations of both arms then
    share one meaning; residual <= 5 mm on the Dex1 finger spheres, exact elsewhere)."""
    boxes = two_arm_body_boxes()
    right = G1DArmModel(urdf_path, device, spheres=RIGHT_ARM_SPHERES, body_boxes=boxes, tcp_offset=TCP_OFFSET)
    kw = dict(body_boxes=boxes, tcp_offset=LEFT_TCP_OFFSET, arm_joints=LEFT_ARM_JOINTS,
              tcp_link=_left_link(right.tcp_link), flange_link=_left_link(right.flange_link))
    raw = left_spheres(urdf_path=urdf_path)
    left = G1DArmModel(urdf_path, device, spheres=raw, **kw)
    order, res = _mirror_order(right, left)
    if sorted(order) != list(range(len(raw))) or res > 0.008:
        raise ValueError(f"left / right sphere models are not mirror images (order {order}, residual {res:.4f} m)")
    if order != list(range(len(raw))):
        left = G1DArmModel(urdf_path, device, spheres=tuple(raw[i] for i in order), **kw)
    return right, left


def arm_arm_clearance(c_a: torch.Tensor, r_a: torch.Tensor, c_b: torch.Tensor, r_b: torch.Tensor):
    """Sphere sets of two arms (centers [N,Sa,3] / [N,Sb,3], radii [N,Sa] / [N,Sb], same frame).
    Returns (d_a [N,Sa], n_a [N,Sa,3], d_b [N,Sb], n_b [N,Sb,3]): per sphere the smallest surface distance to the
    other arm and the unit normal pointing away from the closest sphere of the other arm."""
    diff = c_a[:, :, None] - c_b[:, None]  # [N,Sa,Sb,3]
    dist = diff.norm(dim=-1).clamp_min(1e-9)
    d = dist - r_a[:, :, None] - r_b[:, None]
    da, ia = d.min(dim=2)
    db, ib = d.min(dim=1)
    unit = diff / dist[..., None]
    n_a = torch.gather(unit, 2, ia[..., None, None].expand(-1, -1, 1, 3))[:, :, 0]
    n_b = -torch.gather(unit, 1, ib[:, None, :, None].expand(-1, 1, -1, 3))[:, 0]
    return da, n_a, db, n_b


# ------------------------------------------------------------------ mirror map (shared policy)
_M = torch.tensor([1.0, -1.0, 1.0])


def mirror_vec(v: torch.Tensor) -> torch.Tensor:
    return v * _M.to(v.device, v.dtype)


def mirror_rot(r: torch.Tensor) -> torch.Tensor:
    m = _M.to(r.device, r.dtype)
    return r * m[:, None] * m[None, :]  # M R M


def mirror_joints(q: torch.Tensor) -> torch.Tensor:
    return q * torch.tensor(MIRROR_JOINT_SIGN, device=q.device, dtype=q.dtype)


# ------------------------------------------------------------------ random TCP (tool frame), 2026-11-23
# The commanded pose belongs to a tool frame T = (default TCP of the arm) o delta, delta = (dp, dR) in the default TCP
# frame, per arm and episode (user, 2026-11-23: any tool / grasp point). delta is given to the policy in the right-arm
# convention; the left arm's actual delta is its mirror image (M dp, M dR M), so its tool is the mirror image of the
# right one exactly like its default TCP (Dex1 copied: identical TCP; BrainCo: mirrored TCP).
TOOL_KEYS = ("_tool_dp", "_tool_dR")  # entries of a ``base`` dict: actual per-arm delta [K,2,3] / [K,2,3,3]


def default_tool(model) -> tuple[torch.Tensor, torch.Tensor]:
    """Default TCP of an arm model in its flange frame (pos [3], rot [3,3]), from the URDF at q = 0."""
    from .kinematics import relative_pose

    kin = model.kin
    q0 = torch.zeros(1, len(kin.joint_names), dtype=torch.float64)
    ps = kin.forward(q0, [model.flange_link, model.tcp_link])
    p_, r_ = relative_pose(*ps[model.flange_link], *ps[model.tcp_link])
    p = p_[0] + r_[0] @ model.tcp_offset.double().cpu()
    return p.to(model.device, torch.float32), r_[0].to(model.device, torch.float32)


def tool_actual(dp_right: torch.Tensor, dR_right: torch.Tensor):
    """Right-convention deltas [K,2,3] / [K,2,3,3] -> actual per-arm deltas (left arm mirrored)."""
    dp = torch.stack((dp_right[:, 0], mirror_vec(dp_right[:, 1])), 1)
    dR = torch.stack((dR_right[:, 0], mirror_rot(dR_right[:, 1])), 1)
    return dp, dR


def tool_frames(defaults, dp: torch.Tensor, dR: torch.Tensor):
    """Per-arm tool frames in the flange frame from the actual deltas: [(pos [K,3], rot [K,3,3])] * 2."""
    out = []
    for a, (p0, r0) in enumerate(defaults):
        out.append((p0 + (r0 @ dp[:, a, :, None])[..., 0], r0 @ dR[:, a]))
    return out


def hand_pose_of_tool(tool_p: torch.Tensor, tool_r: torch.Tensor, dp: torch.Tensor, dR: torch.Tensor):
    """Pose of the default TCP for a tool pose (any frame): R_h = R_t dR^T, p_h = p_t - R_h dp. [...,3] / [...,3,3]."""
    rh = tool_r @ dR.transpose(-1, -2)
    return tool_p - (rh @ dp[..., None])[..., 0], rh


def sample_tool_delta(n: int, device, default_prob=0.3, x_range=(-0.10, 0.10), yz=0.05, rot_prob=0.5,
                      rot_max=1.5708):
    """Random right-convention deltas for both arms: [n,2,3], [n,2,3,3]. default_prob: exact default TCP; else
    x in x_range, y / z in +-yz (default TCP frame), with rot_prob a rotation about a random axis by up to rot_max."""
    from .kinematics import axis_angle_to_matrix

    u = lambda lo, hi, *s: lo + (hi - lo) * torch.rand(*s, device=device)  # noqa: E731
    dp = torch.stack((u(x_range[0], x_range[1], n, 2), u(-yz, yz, n, 2), u(-yz, yz, n, 2)), -1)
    ax = torch.randn(n * 2, 3, device=device)
    ax = ax / ax.norm(dim=-1, keepdim=True).clamp_min(1e-9)
    ang = u(0.0, rot_max, n * 2) * (torch.rand(n * 2, device=device) < rot_prob).float()
    dR = axis_angle_to_matrix(ax, ang).reshape(n, 2, 3, 3)
    keep = (torch.rand(n, 2, device=device) < default_prob)
    dp = torch.where(keep[..., None], torch.zeros_like(dp), dp)
    dR = torch.where(keep[..., None, None], torch.eye(3, device=device).expand(n, 2, 3, 3), dR)
    return dp, dR


def tool_obs(dp_right: torch.Tensor, dR_right: torch.Tensor) -> torch.Tensor:
    """Policy input of the deltas (right convention) [K,2,9]: position, 6D rotation."""
    from .kinematics import matrix_to_rot6d

    return torch.cat((dp_right, matrix_to_rot6d(dR_right)), -1)


def forward_tools(geo, q_full: torch.Tensor, base: dict | None = None):
    """(right, left) ArmGeometry of a two-arm geometry object (.r / .l models); tool frames from ``base`` if given."""
    if base is None or TOOL_KEYS[0] not in base:
        return geo.r.forward(q_full), geo.l.forward(q_full)
    if getattr(geo, "_tool_defaults", None) is None:
        geo._tool_defaults = (default_tool(geo.r), default_tool(geo.l))
    (tr_p, tr_r), (tl_p, tl_r) = tool_frames(geo._tool_defaults, base[TOOL_KEYS[0]], base[TOOL_KEYS[1]])
    return geo.r.forward(q_full, tool=(tr_p, tr_r)), geo.l.forward(q_full, tool=(tl_p, tl_r))


# ------------------------------------------------------------------ whole-robot helpers (pure torch; deploy + MuJoCo)
class TwoArmGeometry:
    """Both arm models on one URDF + the joint vector of the whole robot (model joint order). Pure torch copy of
    the class the training task uses (g1d_bimanual.sampling.TwoArmGeometry) for code that must run without the
    simulator packages (g1d_deploy); tests/test_bimanual_deploy.py checks that both give the same numbers."""

    def __init__(self, urdf_path: str, device="cpu"):
        from .arm_geometry import GRIPPER_JOINTS

        self.r, self.l = build_arm_models(urdf_path, device)
        self.models = (self.r, self.l)
        self.joint_names = self.r.joint_names
        self.device = torch.device(device)
        self.lo = torch.stack([m.arm_limits[:, 0] for m in self.models])  # [2,7]
        self.hi = torch.stack([m.arm_limits[:, 1] for m in self.models])
        self.grip_idx = [[self.joint_names.index(j.replace("right_", side + "_", 1)) for j in GRIPPER_JOINTS]
                         for side in ("right", "left")]

    def forward(self, q_full: torch.Tensor, base: dict | None = None):
        """Both arms; with the tool deltas of ``base`` (TOOL_KEYS) the TCP is the tool frame (random TCP)."""
        return forward_tools(self, q_full, base)

    def self_and_arm(self, gr, gl):
        """Self clearance vs the body boxes [N,2,S] (+ normals [N,2,S,3]) and arm-arm clearance [N,2,S] (+ normals)."""
        n, dev = gr.tcp_pos.shape[0], gr.tcp_pos.device
        none = (torch.zeros(n, 1, 3, device=dev), torch.tensor([0.0, 0, 0, 1], device=dev).expand(n, 1, 4),
                torch.ones(n, 1, 3, device=dev), torch.zeros(n, 1, dtype=torch.bool, device=dev))
        _, _, sr = self.r.clearances(gr, *none)
        nr = self.r.last_self_normal
        _, _, sl = self.l.clearances(gl, *none)
        nl = self.l.last_self_normal
        da, na, db, nb = arm_arm_clearance(gr.sphere_centers, gr.sphere_radii, gl.sphere_centers, gl.sphere_radii)
        return (torch.stack((sr, sl), 1), torch.stack((nr, nl), 1), torch.stack((da, db), 1),
                torch.stack((na, nb), 1))


def sphere_jac_and_lead(model, q_full: torch.Tensor, leads: list, eps: float = 1e-3):
    """One batched FK of 8 + len(leads) rows per env: unperturbed, 7 arm joints +eps (sphere Jacobian
    [N,S,3,7]), and the lead configurations. Returns (geometry of row 0, jac, [lead geometries]). Same function as
    g1d_bimanual.actions.sphere_jac_and_lead (kept there for the trained models; this copy has no simulator import)."""
    from dataclasses import fields

    n, j = q_full.shape
    rows = 8 + len(leads)
    qs = q_full[:, None].repeat(1, rows, 1)
    ar = torch.arange(7, device=q_full.device)
    qs[:, 1 + ar, model.arm_joint_idx] += eps
    for k, ql in enumerate(leads):
        qs[:, 8 + k] = ql
    g = model.forward(qs.reshape(n * rows, j))

    def rows_of(k):
        return type(g)(**{f.name: (None if getattr(g, f.name) is None else
                                   getattr(g, f.name).reshape(n, rows, *getattr(g, f.name).shape[1:])[:, k])
                          for f in fields(g)})

    c = g.sphere_centers.reshape(n, rows, -1, 3)
    jac = ((c[:, 1:8] - c[:, :1]) / eps).permute(0, 2, 3, 1)
    return rows_of(0), jac, [rows_of(8 + k) for k in range(len(leads))]
