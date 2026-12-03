"""Batched sphere-to-oriented-box signed surface clearance in Base coordinates.

Contract:
  sphere_centers: float tensor [N,S,3]
  sphere_radii:   float tensor [S] or [N,S]
  box_centers:    float tensor [N,K,3]
  box_quats_xyzw: float tensor [N,K,4]
  box_sizes:      float tensor [N,K,3]  # FULL side lengths in meters
  box_active:     bool tensor [N,K]
  Return: clearance [N,S,K] (negative means overlap), outward normals [N,S,K,3].
Inactive slots get a finite positive clearance (inactive_distance) and zero normals.
No collision safety guarantee is implied; this is an approximate geometric encoder.
"""
import torch


def quat_xyzw_to_matrix(q: torch.Tensor) -> torch.Tensor:
    """Convert normalized or non-normalized xyzw quaternion to rotation matrix."""
    if not torch.jit.is_tracing() and q.shape[-1] != 4:
        raise ValueError("Quaternion last dimension must be 4 (xyzw)")
    q = q / torch.linalg.vector_norm(q, dim=-1, keepdim=True).clamp_min(1e-12)
    x, y, z, w = q.unbind(-1)
    return torch.stack((
        1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w),
        2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w),
        2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y),
    ), dim=-1).reshape(*q.shape[:-1], 3, 3)


def sphere_obb_clearance(
    sphere_centers: torch.Tensor,
    sphere_radii: torch.Tensor,
    box_centers: torch.Tensor,
    box_quats_xyzw: torch.Tensor,
    box_sizes: torch.Tensor,
    box_active: torch.Tensor,
    inactive_distance: float = 10.0,
) -> tuple[torch.Tensor, torch.Tensor]:
    """Return signed clearance and Base-frame outward normals [N,S,K,(3)]."""
    if not torch.jit.is_tracing():  # shape checks (a trace would turn them into constants; 2026-11-20)
        if sphere_centers.ndim != 3 or sphere_centers.shape[-1] != 3:
            raise ValueError("sphere_centers shape must be [N,S,3]")
        n, s, _ = sphere_centers.shape
        if box_centers.ndim != 3 or box_centers.shape[0] != n or box_centers.shape[-1] != 3:
            raise ValueError("box_centers shape must be [N,K,3]")
        k = box_centers.shape[1]
        if box_quats_xyzw.shape != (n, k, 4) or box_sizes.shape != (n, k, 3):
            raise ValueError("box quat/size shape mismatch")
        if box_active.shape != (n, k) or box_active.dtype != torch.bool:
            raise ValueError("box_active shape must be [N,K], bool")
        if sphere_radii.shape not in ((s,), (n, s)):
            raise ValueError("sphere_radii must be [S] or [N,S]")
    # Check positive box sizes and nonzero quaternions when building/resetting a scene;
    # an every-step torch.any(...) guard would force a GPU-to-CPU synchronization.
    # Validate radii once at scene reset, not inside this high-frequency kernel.
    return sphere_obb_clearance_rot(sphere_centers, sphere_radii, box_centers, quat_xyzw_to_matrix(box_quats_xyzw),
                                    box_sizes, box_active, inactive_distance)


def sphere_obb_clearance_rot(
    sphere_centers: torch.Tensor,
    sphere_radii: torch.Tensor,
    box_centers: torch.Tensor,
    rot: torch.Tensor,
    box_sizes: torch.Tensor,
    box_active: torch.Tensor,
    inactive_distance: float = 10.0,
) -> tuple[torch.Tensor, torch.Tensor]:
    """sphere_obb_clearance with the box orientations as rotation matrices rot [N,K,3,3] (no shape checks)."""
    radii = sphere_radii[None, :, None] if sphere_radii.ndim == 1 else sphere_radii[:, :, None]
    delta = sphere_centers[:, :, None, :] - box_centers[:, None, :, :]  # [N,S,K,3]
    local = torch.einsum('nkij,nskj->nski', rot.transpose(-1, -2), delta)
    half = box_sizes[:, None, :, :] / 2
    q = torch.abs(local) - half
    outside_vec = torch.clamp(q, min=0)
    outside_mag = torch.linalg.vector_norm(outside_vec, dim=-1)
    inside_mag = torch.minimum(torch.amax(q, dim=-1), torch.zeros_like(outside_mag))
    clearance = outside_mag + inside_mag - radii

    closest = torch.minimum(torch.maximum(local, -half), half)
    diff = local - closest
    diff_norm = torch.linalg.vector_norm(diff, dim=-1, keepdim=True)
    normal_outside = diff / diff_norm.clamp_min(1e-10)

    # Interior: choose nearest box face as stable outward normal.
    face_remaining = half - torch.abs(local)
    axis_idx = torch.argmin(face_remaining, dim=-1, keepdim=True)
    axis_sign = torch.where(torch.gather(local, -1, axis_idx) < 0,
                            -torch.ones_like(axis_idx, dtype=local.dtype),
                            torch.ones_like(axis_idx, dtype=local.dtype))
    normal_inside = torch.zeros_like(local).scatter_(-1, axis_idx, axis_sign)
    normal_local = torch.where(diff_norm > 1e-10, normal_outside, normal_inside)
    normal_base = torch.einsum('nkij,nskj->nski', rot, normal_local)

    active = box_active[:, None, :]
    clearance = torch.where(active, clearance, torch.full_like(clearance, inactive_distance))
    normal_base = torch.where(active[..., None], normal_base, torch.zeros_like(normal_base))
    return clearance, normal_base


def obb_obb_separated(
    ca: torch.Tensor, ra: torch.Tensor, sa: torch.Tensor,
    cb: torch.Tensor, rb: torch.Tensor, sb: torch.Tensor,
    margin: float = 0.0,
) -> torch.Tensor:
    """Separating-axis test between oriented boxes (broadcasting over leading dims).

    ca/cb: centers [...,3]; ra/rb: rotation matrices [...,3,3] (columns = box axes); sa/sb: FULL sizes [...,3].
    Returns True where the boxes, each inflated by ``margin`` / 2 on every face, do not overlap.
    """
    batch = torch.broadcast_shapes(ca.shape[:-1], ra.shape[:-2], sa.shape[:-1],
                                   cb.shape[:-1], rb.shape[:-2], sb.shape[:-1])
    ca, cb, sa, sb = (t.expand(*batch, 3) for t in (ca, cb, sa, sb))
    ra, rb = ra.expand(*batch, 3, 3), rb.expand(*batch, 3, 3)
    ha, hb = sa / 2 + margin / 2, sb / 2 + margin / 2
    axes_a = ra.transpose(-1, -2)  # rows = axes [...,3,3]
    axes_b = rb.transpose(-1, -2)
    cross = torch.linalg.cross(axes_a[..., :, None, :], axes_b[..., None, :, :]).flatten(-3, -2)  # [...,9,3]
    cn = torch.linalg.vector_norm(cross, dim=-1, keepdim=True)
    cross = torch.where(cn > 1e-6, cross / cn.clamp_min(1e-6), torch.zeros_like(cross))
    axes = torch.cat((axes_a, axes_b, cross), dim=-2)  # [...,15,3]
    d = torch.abs(torch.einsum("...li,...i->...l", axes, cb - ca))
    proj_a = torch.einsum("...li,...ji->...lj", axes, axes_a).abs()  # [...,15,3]
    proj_b = torch.einsum("...li,...ji->...lj", axes, axes_b).abs()
    r = (proj_a * ha[..., None, :]).sum(-1) + (proj_b * hb[..., None, :]).sum(-1)
    valid_axis = torch.linalg.vector_norm(axes, dim=-1) > 0.5
    return ((d > r) & valid_axis).any(dim=-1)
