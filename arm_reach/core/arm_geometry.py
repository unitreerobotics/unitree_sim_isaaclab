"""Right-arm collision model of the active robot: link-attached spheres (arm) and boxes (body), all in the frame
of ``FRAME_LINK`` (the torso; a pillar-mounted arm: the pillar top).

All robot-specific constants come from ``robots/<ARM_ROBOT>.yaml`` (g1d_scene_core/robot_spec.py; default G1-D).
The spheres / boxes are an approximation for shaping, observations and the arm-vs-body check; physical contact in
simulation is the obstacle collision oracle.
"""
from __future__ import annotations

from dataclasses import dataclass

import torch

from .kinematics import UrdfKinematics, matrix_to_quat_xyzw, relative_pose
from .obb import sphere_obb_clearance
from .robot_spec import ee_links, ee_mount, load_spec

@dataclass(frozen=True)
class Sphere:
    link: str
    center: tuple[float, float, float]
    radius: float
    self_check: str = "all"  # "all" | "no_torso" | "no_chest" (neither torso nor chest box) | "none" | "skip:box,box"


@dataclass(frozen=True)
class BodyBox:
    name: str
    link: str
    center: tuple[float, float, float]
    size: tuple[float, float, float]  # full side lengths



from .robot_spec import SPEC  # noqa: E402  (the active robot, loaded once)
ROBOT = SPEC.name
URDF_PATH = SPEC.urdf
FRAME_LINK = SPEC.frame_link
RIGHT_ARM_JOINTS = SPEC.arm_joints  # the controlled arm (named "right" for historical reasons)
LIFT_JOINTS = SPEC.lift_joints  # two prismatic stages, the lift height is split equally
WAIST_PITCH_JOINT = SPEC.waist_pitch_joint  # may be a virtual (range 0) joint, see robot_spec.build_urdf
WAIST_YAW_JOINT = SPEC.waist_yaw_joint
TCP_LINK = SPEC.ee_base_link  # end-effector base link (Dex1 base)
TCP_OFFSET = SPEC.tcp_offset  # grasp center in TCP_LINK (Dex1: middle of the finger-pad gap)
# Tool frame relative to the arm's last link (the wrist flange). With per-episode tool randomization
# (ArmTaskCfg.tool_random) the policy is told the tool offset and works for any end effector (gripper, hand).
FLANGE_LINK = SPEC.flange_link
EE_MOUNT_POS, EE_MOUNT_ROT = ee_mount(URDF_PATH, FLANGE_LINK, TCP_LINK)  # end-effector base in the flange frame
DEX1_TOOL_POS = tuple(EE_MOUNT_POS[i] + sum(EE_MOUNT_ROT[i][k] * TCP_OFFSET[k] for k in range(3)) for i in range(3))
DEX1_TOOL_ROT = EE_MOUNT_ROT  # the Dex1 TCP frame = its base frame
EE_LINKS = frozenset(ee_links(URDF_PATH, FLANGE_LINK))
GRIPPER_JOINTS = SPEC.gripper_joints
GRIPPER_OPEN = SPEC.gripper_open  # largest |q| of a hand joint when open (Dex1: 0.041 m per finger; 0 = closed)
GRIPPER_Q_OPEN = SPEC.gripper_q_open  # per hand joint (GRIPPER_JOINTS order)
GRIPPER_Q_CLOSED = SPEC.gripper_q_closed


def grip_to_q(g):
    """Hand joint positions [..., J] for openings g [...] (0 closed .. 1 open); torch or numpy."""
    import numpy as np
    lo, hi = np.asarray(GRIPPER_Q_CLOSED, np.float32), np.asarray(GRIPPER_Q_OPEN, np.float32)
    if isinstance(g, torch.Tensor):
        lo_t, hi_t = torch.as_tensor(lo, device=g.device), torch.as_tensor(hi, device=g.device)
        return lo_t + g[..., None] * (hi_t - lo_t)
    return lo + np.asarray(g, np.float32)[..., None] * (hi - lo)


def q_to_grip(q):
    """Opening 0..1 [...] from hand joint positions [..., J] (mean over the joints that move)."""
    import numpy as np
    lo, hi = np.asarray(GRIPPER_Q_CLOSED, np.float32), np.asarray(GRIPPER_Q_OPEN, np.float32)
    use = np.abs(hi - lo) > 1e-6
    span = np.where(use, hi - lo, 1.0)
    if isinstance(q, torch.Tensor):
        lo_t, sp_t = torch.as_tensor(lo, device=q.device), torch.as_tensor(span, device=q.device)
        return ((q - lo_t) / sp_t)[..., torch.as_tensor(use, device=q.device)].mean(-1).clamp(0.0, 1.0)
    return np.clip(((np.asarray(q) - lo) / span)[..., use].mean(-1), 0.0, 1.0)
SHOULDER_LINK = SPEC.shoulder_link
ELBOW_LINK = SPEC.elbow_link


# arm spheres: arm links, end-effector base and fingers (valid for any finger opening)
RIGHT_ARM_SPHERES: tuple[Sphere, ...] = tuple(
    Sphere(s["link"], tuple(float(v) for v in s["center"]), float(s["radius"]), s.get("self_check", "all"))
    for s in SPEC.spheres)

# Body parts the arm must not hit
BODY_BOXES: tuple[BodyBox, ...] = tuple(
    BodyBox(b["name"], b["link"], tuple(float(v) for v in b["center"]), tuple(float(v) for v in b["size"]))
    for b in SPEC.body_boxes)


@dataclass
class ArmGeometry:
    """FK result, everything in the torso frame except ``frame_*`` (torso in the URDF root frame)."""

    frame_pos: torch.Tensor  # [N,3]
    frame_rot: torch.Tensor  # [N,3,3]
    tcp_pos: torch.Tensor  # [N,3]
    tcp_rot: torch.Tensor  # [N,3,3]
    sphere_centers: torch.Tensor  # [N,S,3]
    body_pos: torch.Tensor  # [N,B,3]
    body_quat: torch.Tensor  # [N,B,4] xyzw
    gravity: torch.Tensor  # [N,3] unit gravity direction (root assumed upright)
    sphere_radii: torch.Tensor | None = None  # [N,S] (per row: the end-effector spheres may differ)


class G1DArmModel:
    """FK + collision geometry of the G1-D right arm, batched and device-agnostic."""

    def __init__(self, urdf_path: str, device: str | torch.device = "cpu",
                 spheres: tuple[Sphere, ...] = RIGHT_ARM_SPHERES, body_boxes: tuple[BodyBox, ...] = BODY_BOXES,
                 tcp_offset: tuple[float, float, float] = TCP_OFFSET,
                 arm_joints: tuple[str, ...] = RIGHT_ARM_JOINTS, tcp_link: str = TCP_LINK,
                 flange_link: str = FLANGE_LINK):
        """arm_joints / tcp_link / flange_link: the arm this model describes (default: the spec's arm, the right one);
        g1d_scene_core.bimanual builds the left arm with them."""
        self.kin = UrdfKinematics(urdf_path)
        self.tcp_link, self.flange_link, self.arm_joints = tcp_link, flange_link, tuple(arm_joints)
        self.device = torch.device(device)
        self.joint_names = self.kin.joint_names
        self.arm_joint_idx = torch.tensor([self.joint_names.index(n) for n in self.arm_joints], device=self.device)
        self.arm_limits = self.kin.joint_limits[self.arm_joint_idx.cpu()].to(self.device, torch.float32)
        self.spheres, self.body_boxes = spheres, body_boxes
        self._sphere_links = sorted({s.link for s in spheres})
        self._box_links = sorted({b.link for b in body_boxes})
        self._fk_links = sorted({FRAME_LINK, tcp_link, flange_link, *self._sphere_links, *self._box_links})
        f32 = dict(device=self.device, dtype=torch.float32)
        self.sphere_local = torch.tensor([s.center for s in spheres], **f32)
        self.sphere_radii = torch.tensor([s.radius for s in spheres], **f32)
        self._sphere_link_of = [s.link for s in spheres]
        self.body_local = torch.tensor([b.center for b in body_boxes], **f32)
        self.body_size = torch.tensor([b.size for b in body_boxes], **f32)
        self._box_link_of = [b.link for b in body_boxes]
        self.tcp_offset = torch.tensor(tcp_offset, **f32)
        mask = torch.ones(len(spheres), len(body_boxes), dtype=torch.bool, device=self.device)
        for i, s in enumerate(spheres):
            for k, b in enumerate(body_boxes):
                skip = s.self_check[5:].split(",") if s.self_check.startswith("skip:") else ()
                if (s.self_check == "none" or (s.self_check in ("no_torso", "no_chest") and b.name == "torso")
                        or (s.self_check == "no_chest" and b.name == "chest") or b.name in skip):
                    mask[i, k] = False
        self.self_mask = mask  # [S,B]

    @property
    def num_spheres(self) -> int:
        return len(self.spheres)

    @property
    def num_body_boxes(self) -> int:
        return len(self.body_boxes)

    def full_q(self, arm_q: torch.Tensor, base_q: dict[str, torch.Tensor] | None = None) -> torch.Tensor:
        """Assemble FK joint vector: arm joints from ``arm_q`` [N,7], others from ``base_q`` or 0."""
        q = torch.zeros(arm_q.shape[0], len(self.joint_names), device=arm_q.device, dtype=arm_q.dtype)
        q[:, self.arm_joint_idx] = arm_q
        for name, val in (base_q or {}).items():
            if not name.startswith("_"):  # ("_tool_*": random TCP deltas of the bimanual task, not joints)
                q[:, self.joint_names.index(name)] = val
        return q

    def forward(self, q: torch.Tensor, tool: tuple[torch.Tensor, torch.Tensor] | None = None) -> ArmGeometry:
        """See forward_raw; the body boxes as quaternions (xyzw)."""
        fp, fr, tcp, tr, sph, bpos, brot, g, radii = self.forward_raw(q, tool)
        return ArmGeometry(fp, fr, tcp, tr, sph, bpos, matrix_to_quat_xyzw(brot), g, radii)

    def forward_raw(self, q: torch.Tensor, tool: tuple[torch.Tensor, torch.Tensor] | None = None):
        """q: [N, len(joint_names)] in ``self.joint_names`` order (float32).

        tool: optional per-row tool frame (pos [N,3], rot [N,3,3]) in the flange frame (FLANGE_LINK); the returned
        ``tcp_*`` is then that tool frame. Default: the Dex1 TCP."""
        # one level-batched FK of all links needed (2026-11-20; same math as kin.forward + relative_pose per link)
        if not hasattr(self, "_fk_rows"):
            li = {l: i for i, l in enumerate(self._fk_links)}
            dev = self.device
            self._fk_rows = dict(
                frame=li[FRAME_LINK], tcp=li[self.tcp_link], flange=li[self.flange_link],
                sph=torch.tensor([li[l] for l in self._sphere_link_of], dtype=torch.long, device=dev),
                box=torch.tensor([li[l] for l in self._box_link_of], dtype=torch.long, device=dev))
        ix = self._fk_rows
        P, Rm = self.kin.forward_stacked(q, self._fk_links)  # [N,L,3], [N,L,3,3]
        fp, fr = P[:, ix["frame"]], Rm[:, ix["frame"]]
        rel_p, rel_r = relative_pose(fp, fr, P, Rm)  # all links in the frame link's frame

        def attach(rows: torch.Tensor, local: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
            pos, rot = rel_p[:, rows], rel_r[:, rows]  # [N,M,3], [N,M,3,3]
            return pos + (rot @ local[None, :, :, None])[..., 0], rot

        sph, _ = attach(ix["sph"], self.sphere_local)
        bpos, brot = attach(ix["box"], self.body_local)
        if tool is None:
            tp, tr = rel_p[:, ix["tcp"]], rel_r[:, ix["tcp"]]
            tcp = tp + (tr @ self.tcp_offset)
        else:
            fpos, frot = rel_p[:, ix["flange"]], rel_r[:, ix["flange"]]
            tcp = fpos + (frot @ tool[0][..., None])[..., 0]
            tr = frot @ tool[1]
        radii = self.sphere_radii.expand(q.shape[0], -1)
        g = -fr[:, 2, :]  # R^T (0,0,-1): third row of R, negated
        return fp, fr, tcp, tr, sph, bpos, brot, g, radii  # brot: body box rotations [N,B,3,3]

    def clearances(
        self,
        geom: ArmGeometry,
        obs_pos: torch.Tensor,
        obs_quat: torch.Tensor,
        obs_size: torch.Tensor,
        obs_active: torch.Tensor,
        inactive_distance: float = 10.0,
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """Per-sphere min obstacle clearance [N,S], its outward normal [N,S,3], min self clearance [N,S]."""
        radii = geom.sphere_radii if geom.sphere_radii is not None else self.sphere_radii
        d, nrm = sphere_obb_clearance(geom.sphere_centers, radii, obs_pos, obs_quat, obs_size,
                                      obs_active, inactive_distance)
        d_min, k = d.min(dim=-1)
        n_min = torch.gather(nrm, 2, k[..., None, None].expand(-1, -1, 1, 3))[:, :, 0]
        n = geom.body_pos.shape[0]
        ones = torch.ones(n, self.num_body_boxes, dtype=torch.bool, device=geom.body_pos.device)
        ds, ns = sphere_obb_clearance(geom.sphere_centers, radii, geom.body_pos, geom.body_quat,
                                      self.body_size.expand(n, -1, -1), ones, inactive_distance)
        ds = torch.where(self.self_mask[None], ds, torch.full_like(ds, inactive_distance))
        ds_min, kb = ds.min(dim=-1)
        self.last_self_normal = torch.gather(ns, 2, kb[..., None, None].expand(-1, -1, 1, 3))[:, :, 0]  # [N,S,3]
        return d_min, n_min, ds_min
