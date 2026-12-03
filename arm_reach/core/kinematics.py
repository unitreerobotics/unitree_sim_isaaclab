"""Batched URDF forward kinematics in pure PyTorch (no Isaac dependency).

Used for everything the policy needs from joint positions alone (TCP pose, collision spheres,
self-collision boxes, gravity direction). The same code runs on the real robot from measured joint
positions, so train and deploy observations are computed identically.

Conventions: quaternions are xyzw (same as Isaac Lab 3 and ``obb.py``), rotations are 3x3 matrices.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import torch


def _floats(text: str | None, n: int, default: float = 0.0) -> list[float]:
    if not text:
        return [default] * n
    vals = [float(v) for v in text.split()]
    if len(vals) != n:
        raise ValueError(f"expected {n} values, got '{text}'")
    return vals


def rpy_to_matrix(r: float, p: float, y: float) -> torch.Tensor:
    """URDF fixed-axis roll-pitch-yaw (R = Rz(y) Ry(p) Rx(r)), float64."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return torch.tensor(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=torch.float64,
    )


def axis_angle_to_matrix(axis: torch.Tensor, angle: torch.Tensor) -> torch.Tensor:
    """Rodrigues. axis [3] (unit), angle [N] -> [N,3,3]."""
    x, y, z = axis.unbind(-1)
    c, s = torch.cos(angle), torch.sin(angle)
    C = 1 - c
    return torch.stack(
        (
            c + x * x * C, x * y * C - z * s, x * z * C + y * s,
            y * x * C + z * s, c + y * y * C, y * z * C - x * s,
            z * x * C - y * s, z * y * C + x * s, c + z * z * C,
        ),
        dim=-1,
    ).reshape(*angle.shape, 3, 3)


def matrix_to_quat_xyzw(m: torch.Tensor) -> torch.Tensor:
    """Rotation matrix [...,3,3] -> unit quaternion xyzw [...,4] with w >= 0 (Shepperd: largest-component branch)."""
    m00, m11, m22 = m[..., 0, 0], m[..., 1, 1], m[..., 2, 2]
    m01, m02, m10, m12, m20, m21 = m[..., 0, 1], m[..., 0, 2], m[..., 1, 0], m[..., 1, 2], m[..., 2, 0], m[..., 2, 1]
    # 4*q_i^2 for (x, y, z, w)
    sq = torch.stack((1 + m00 - m11 - m22, 1 - m00 + m11 - m22, 1 - m00 - m11 + m22, 1 + m00 + m11 + m22), -1)
    # candidate quaternions (unnormalized, each scaled by 4*q_i) from each branch, rows = branch
    cand = torch.stack((
        torch.stack((sq[..., 0], m01 + m10, m02 + m20, m21 - m12), -1),
        torch.stack((m01 + m10, sq[..., 1], m12 + m21, m02 - m20), -1),
        torch.stack((m02 + m20, m12 + m21, sq[..., 2], m10 - m01), -1),
        torch.stack((m21 - m12, m02 - m20, m10 - m01, sq[..., 3]), -1),
    ), -2)
    best = sq.argmax(dim=-1, keepdim=True)
    q = torch.gather(cand, -2, best[..., None].expand(*best.shape, 4))[..., 0, :]
    q = q / torch.linalg.vector_norm(q, dim=-1, keepdim=True).clamp_min(1e-12)
    return torch.where(q[..., 3:4] < 0, -q, q)


def matrix_to_rot6d(m: torch.Tensor) -> torch.Tensor:
    """First two columns of the rotation matrix (continuous 6D representation) [...,6]."""
    return torch.cat((m[..., :, 0], m[..., :, 1]), dim=-1)


@dataclass
class _Joint:
    name: str
    type: str
    parent: str
    child: str
    origin_rot: torch.Tensor  # [3,3] float64
    origin_pos: torch.Tensor  # [3] float64
    axis: torch.Tensor  # [3] float64 (unit)
    lower: float
    upper: float


class UrdfKinematics:
    """Forward kinematics of a URDF tree, batched over environments.

    Args:
        urdf_path: URDF file.
        root_link: Link whose frame is the FK origin (default: the URDF root).
    """

    def __init__(self, urdf_path: str, root_link: str | None = None):
        root = ET.parse(urdf_path).getroot()
        self.links = [l.get("name") for l in root.findall("link")]
        joints: list[_Joint] = []
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = _floats(o.get("xyz") if o is not None else None, 3)
            rpy = _floats(o.get("rpy") if o is not None else None, 3)
            a = j.find("axis")
            axis = torch.tensor(_floats(a.get("xyz"), 3) if a is not None else [1.0, 0.0, 0.0], dtype=torch.float64)
            if torch.linalg.vector_norm(axis) > 0:
                axis = axis / torch.linalg.vector_norm(axis)
            lim = j.find("limit")
            lower = float(lim.get("lower", "-inf")) if lim is not None else -math.inf
            upper = float(lim.get("upper", "inf")) if lim is not None else math.inf
            joints.append(_Joint(j.get("name"), j.get("type"), j.find("parent").get("link"), j.find("child").get("link"),
                                 rpy_to_matrix(*rpy), torch.tensor(xyz, dtype=torch.float64), axis, lower, upper))
        children = {j.child for j in joints}
        roots = [l for l in self.links if l not in children]
        if root_link is None:
            if len(roots) != 1:
                raise ValueError(f"URDF has {len(roots)} roots: {roots}")
            root_link = roots[0]
        if root_link != roots[0]:
            raise ValueError("FK origin must be the URDF root link (re-express frames afterwards)")
        self.root_link = root_link
        # topological order (parents before children)
        by_parent: dict[str, list[_Joint]] = {}
        for j in joints:
            by_parent.setdefault(j.parent, []).append(j)
        order, stack = [], [root_link]
        while stack:
            p = stack.pop()
            for j in by_parent.get(p, []):
                order.append(j)
                stack.append(j.child)
        self._joints = order
        self._joint_of_child = {j.child: j for j in order}
        self.joint_names = [j.name for j in order if j.type in ("revolute", "continuous", "prismatic")]
        self._q_index = {n: i for i, n in enumerate(self.joint_names)}
        jmap = {j.name: j for j in order}
        self.joint_limits = torch.tensor(
            [[jmap[n].lower, jmap[n].upper] for n in self.joint_names], dtype=torch.float64
        )

    def chain(self, link: str) -> list[str]:
        """Links from the root to ``link`` (inclusive)."""
        out = [link]
        while out[-1] in self._joint_of_child:
            out.append(self._joint_of_child[out[-1]].parent)
        return out[::-1]

    def forward(
        self, q: torch.Tensor, links: list[str] | None = None
    ) -> dict[str, tuple[torch.Tensor, torch.Tensor]]:
        """Poses of ``links`` in the root frame.

        Args:
            q: [N, len(self.joint_names)] joint positions in ``self.joint_names`` order.
            links: Links to return (default: all). Only their ancestors are computed.

        Returns:
            ``{link: (pos [N,3], rot [N,3,3])}``.
        """
        if q.ndim != 2 or q.shape[1] != len(self.joint_names):
            raise ValueError(f"q must be [N,{len(self.joint_names)}], got {tuple(q.shape)}")
        n, dev, dt = q.shape[0], q.device, q.dtype
        wanted = set(self.links) if links is None else {l for link in links for l in self.chain(link)}
        eye = torch.eye(3, device=dev, dtype=dt).expand(n, 3, 3)
        poses: dict[str, tuple[torch.Tensor, torch.Tensor]] = {
            self.root_link: (torch.zeros(n, 3, device=dev, dtype=dt), eye)
        }
        for j in self._joints:
            if j.child not in wanted:
                continue
            pp, pr = poses[j.parent]
            o_rot = j.origin_rot.to(dev, dt)
            o_pos = j.origin_pos.to(dev, dt)
            rot = pr @ o_rot
            pos = pp + (pr @ o_pos)
            if j.type in ("revolute", "continuous"):
                rot = rot @ axis_angle_to_matrix(j.axis.to(dev, dt), q[:, self._q_index[j.name]])
            elif j.type == "prismatic":
                pos = pos + (rot @ j.axis.to(dev, dt)) * q[:, self._q_index[j.name], None]
            poses[j.child] = (pos, rot)
        return {l: poses[l] for l in (links if links is not None else self.links)}


    # ------------------------------------------------------------------ level-batched FK (2026-11-20)
    def _plan(self, links: tuple[str, ...], device: torch.device, dtype: torch.dtype) -> dict:
        """Precomputed schedule for forward_stacked: the joints needed for ``links`` grouped by tree depth (the
        parent link of every joint of level d is the child of a joint of level d-1, or the root), constants as
        tensors on device / dtype (built once per (links, device, dtype))."""
        key = (links, str(device), dtype)
        cache = self.__dict__.setdefault("_plans", {})
        if key in cache:
            return cache[key]
        wanted = {l for link in links for l in self.chain(link)}
        joints = [j for j in self._joints if j.child in wanted]
        depth = {self.root_link: 0}
        for j in joints:  # topological order: parents first
            depth[j.child] = depth[j.parent] + 1
        levels, slot = [], {self.root_link: (0, 0)}  # link -> (level, index in level); level 0 = root
        for d in range(1, max(depth[j.child] for j in joints) + 1) if joints else []:
            lj = [j for j in joints if depth[j.child] == d]
            for i, j in enumerate(lj):
                slot[j.child] = (d, i)
            levels.append(lj)
        kw = dict(device=device, dtype=dtype)
        all_j = [j for lv in levels for j in lv]
        o_rot = torch.stack([j.origin_rot for j in all_j]).to(**kw) if all_j else torch.zeros(0, 3, 3, **kw)
        o_pos = torch.stack([j.origin_pos for j in all_j]).to(**kw) if all_j else torch.zeros(0, 3, **kw)
        axis = torch.stack([j.axis for j in all_j]).to(**kw) if all_j else torch.zeros(0, 3, **kw)
        rev = torch.tensor([j.type in ("revolute", "continuous") for j in all_j], device=device)
        pri = torch.tensor([j.type == "prismatic" for j in all_j], device=device)
        n_q = len(self.joint_names)  # index n_q = an appended zero column (fixed joints)
        qi = torch.tensor([self._q_index[j.name] if j.type in ("revolute", "continuous", "prismatic") else n_q
                           for j in all_j], device=device, dtype=torch.long)
        plan_levels, off = [], 0
        for d, lj in enumerate(levels, start=1):
            par = torch.tensor([slot[j.parent][1] for j in lj], device=device, dtype=torch.long)
            plan_levels.append((off, off + len(lj), par))
            off += len(lj)
        # output gather: index into the concatenation [root, level 1, level 2, ...]
        start = [0, 1]
        for lj in levels:
            start.append(start[-1] + len(lj))
        out_idx = torch.tensor([start[slot[l][0]] + slot[l][1] for l in links], device=device, dtype=torch.long)
        # Rodrigues R(t) = I + sin t K + (1 - cos t) K^2 with K = [axis]x; fixed / prismatic joints: K = 0
        x, y, z = axis.unbind(-1)
        zero = torch.zeros_like(x)
        K = torch.stack((zero, -z, y, z, zero, -x, -y, x, zero), -1).reshape(-1, 3, 3) * rev[:, None, None]
        # local transform T_j(q) = [o_rot R(q) | o_pos + o_rot axis q_prismatic] as 4x4 rows: o_rot (I + s K + C K^2)
        plan = dict(levels=plan_levels, rev=rev, pri=pri, qi=qi, out_idx=out_idx,
                    oK=torch.cat((o_rot, o_rot @ K, o_rot @ K @ K), -1),  # [J,3,9]: o_rot | o_rot K | o_rot K^2
                    o_pos=o_pos, pri_dir=(o_rot @ axis[..., None])[..., 0],
                    bottom=torch.tensor([0.0, 0.0, 0.0, 1.0], **kw))
        cache[key] = plan
        return plan

    def forward_stacked(self, q: torch.Tensor, links: list[str] | tuple[str, ...]) -> tuple[torch.Tensor, torch.Tensor]:
        """Same poses as forward(q, links), stacked in the order of ``links``: pos [N,L,3], rot [N,L,3,3]. All joint
        rotations in one batched Rodrigues, then one composition per tree level (instead of ~15 small tensor ops per
        joint - the per-op overhead dominates at batch size 1, 2026-11-20: ~10 us per op on the Jetson Orin)."""
        if not torch.jit.is_tracing() and (q.ndim != 2 or q.shape[1] != len(self.joint_names)):
            raise ValueError(f"q must be [N,{len(self.joint_names)}], got {tuple(q.shape)}")
        n, dev, dt = q.shape[0], q.device, q.dtype
        p = self._plan(tuple(links), dev, dt)
        qa = torch.cat((q, torch.zeros(n, 1, device=dev, dtype=dt)), 1)[:, p["qi"]]  # [N,J]
        j = qa.shape[1]
        # [N,J,9,1] coefficients (1, sin, 1 - cos) per row block -> o_rot R(q) = oK @ coef
        s_, c_ = torch.sin(qa), torch.cos(qa)
        coef = torch.stack((torch.ones_like(qa), s_, 1 - c_), -1)  # [N,J,3]
        eye = torch.eye(3, device=dev, dtype=dt)
        coef9 = (coef[..., :, None, None] * eye).reshape(n, j, 9, 3)  # block-diagonal expansion
        l_rot = p["oK"] @ coef9  # [N,J,3,3]
        l_pos = p["o_pos"] + p["pri_dir"] * (qa * p["pri"])[..., None]  # [N,J,3]
        T = torch.cat((torch.cat((l_rot, l_pos[..., None]), -1), p["bottom"].expand(n, j, 1, 4)), -2)  # [N,J,4,4]
        W = [torch.eye(4, device=dev, dtype=dt).expand(n, 1, 4, 4)]
        for a, b, par in p["levels"]:
            W.append(W[-1][:, par] @ T[:, a:b])
        W = torch.cat(W, 1)[:, p["out_idx"]]
        return W[..., :3, 3], W[..., :3, :3]


def relative_pose(
    frame_pos: torch.Tensor, frame_rot: torch.Tensor, pos: torch.Tensor, rot: torch.Tensor
) -> tuple[torch.Tensor, torch.Tensor]:
    """Express (pos, rot) [N,...,3]/[N,...,3,3] in the frame (frame_pos [N,3], frame_rot [N,3,3])."""
    rt = frame_rot.transpose(-1, -2)
    extra = pos.ndim - 2
    rt_b = rt.reshape(rt.shape[0], *([1] * extra), 3, 3)
    fp_b = frame_pos.reshape(frame_pos.shape[0], *([1] * extra), 3)
    return (rt_b @ (pos - fp_b)[..., None])[..., 0], rt_b @ rot


def rotation_error(rot_goal: torch.Tensor, rot_cur: torch.Tensor) -> torch.Tensor:
    """Axis-angle vector [N,3] of R_goal R_cur^T (rotation taking current to goal, expressed in the common frame)."""
    q = matrix_to_quat_xyzw(rot_goal @ rot_cur.transpose(-1, -2))  # w >= 0 -> angle in [0, pi]
    v, w = q[..., :3], q[..., 3]
    s = torch.linalg.vector_norm(v, dim=-1)
    angle = 2 * torch.atan2(s, w)
    scale = torch.where(s > 1e-7, angle / s.clamp_min(1e-7), torch.full_like(s, 2.0))
    return v * scale[..., None]
