"""The robot's cameras as the ROBOT knows them - never asked from the simulator.

    intrinsics + lens distortion   the camera calibration file (uniclib format: the one the running simulation selected,
                                   $UNITREE_CAMERA_CALIB): the same file on the real robot
    where a camera is mounted      a link of the robot's URDF + a fixed offset from the calibration file (head mount
                                   handeye.head, wrist hand-eye); without a usable entry the fallback mounts of
                                   `MOUNTS` below (stereo extrinsic / camera link of the gripper)
    where that link is now         forward kinematics of the URDF with the joint positions the robot reports over
                                   DDS (launcher/reach_exec.py: camera_views)

The simulator builds its cameras from the same calibration file and the same mounts (tasks/common_config/
*_camera_configs.py), so images and this model agree; on the real robot the model is the same and the images come
from the real lenses.

No Isaac Lab import here (the launcher runs without it): the calibration helpers are loaded from their file.
"""
from __future__ import annotations

import functools
import importlib.util
import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ROS / OpenCV camera frame (x right, y down, z forward) in a link frame with x forward, z up
_CAM_IN_XFWD_LINK = (-0.5, 0.5, -0.5, 0.5)
# Dex1 gripper camera link: optical axis = link +x, image down = -link y, image right = link z; lens 2.4 mm in front
_DEX1_LENS = (0.0024, 0.0, 0.0)
# camera link in the Dex1 base link, for robots whose URDF has no camera link (fixed joint of g1_d_with_dex1_1.urdf)
_DEX1_CAMERA_IN_BASE = ((0.068743, 0.0, 0.047476), (1.5708, 0.5236, 0.0))  # xyz, rpy

# image name -> the calibration names of its views, left to right in the image
IMAGES = {"head": (("left", "head_left"), ("right", "head_right")),
          "left_wrist": (("mono", "left_wrist"),), "right_wrist": (("mono", "right_wrist"),)}

# robot -> fallback head / wrist mount when the calibration has none (tasks/common_config/<robot>_camera_configs.py). "module": one link, the left eye half a baseline
# to the left of `centre`, the right eye by the calibrated stereo extrinsic; "eyes": a link per eye.
MOUNTS = {
    "g1d": {"head": {"kind": "module", "link": "Body_Depth_Camera_Link", "centre": (0.0, -0.0325, 0.0)},
            "wrist": "camera_link"},
    "r1a7d": {"head": {"kind": "module", "link": "head_yaw_Link", "centre": (0.085, 0.0, 0.0)},
              "wrist": "camera_link"},
    "h2d": {"head": {"kind": "eyes", "links": ("head_left_eye_link", "head_right_eye_link")},
            "wrist": "dex1_base"},
}
DEFAULT_BASELINE = 0.060


@functools.lru_cache(maxsize=1)
def _cc():
    """tasks/common_config/camera_calibration.py as a plain module (its package would import Isaac Lab)."""
    path = os.path.join(REPO, "tasks", "common_config", "camera_calibration.py")
    spec = importlib.util.spec_from_file_location("_unitree_camera_calibration", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _intrinsics(name: str):
    intr = _cc().get_intrinsics(name)
    if intr is None:
        return None
    model = str(intr.get("camera_model", "pinhole")).lower()
    keys = ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6") if model == "pinhole" else ("k1", "k2", "k3", "k4")
    coeffs = {k: float(intr.get(k, 0.0)) for k in keys}
    if model == "pinhole":
        # a radial polynomial that folds back inside the image (strong wrist lenses) is only valid where it was
        # calibrated: the monotonic rational form fitted to it is used instead - as the simulated lens does
        # (tasks/common_config/camera_configs.py calibrated_pinhole_spawn)
        fit = _cc().monotonic_radial_fit(intr)
        if fit is not None:
            coeffs.update({k: float(fit[k]) for k in ("k1", "k2", "k3", "k4", "k5", "k6")})
    return {"width": int(intr["width"]), "height": int(intr["height"]),
            "K": [[float(intr["fx"]), 0.0, float(intr["cx"])], [0.0, float(intr["fy"]), float(intr["cy"])], [0.0, 0.0, 1.0]],
            "distortion": {"model": model, **coeffs}}


def views(robot: str, end_effector: str, urdf_path: str, links: list) -> dict:
    """{image: [view, ...]} for the robot: per view its eye, calibration name, intrinsics (K, size, distortion) and
    mount (link of the URDF, pos [m], quat_xyzw of the optical frame in that link). ``links``: the URDF's link names
    (a mount whose link the URDF does not have is left out). {} for a robot without a camera description here."""
    m = MOUNTS.get(robot)
    if m is None:
        return {}
    cc = _cc()
    out = {}
    # ---- head
    head = m["head"]
    calib_head = cc.get_head_mount()
    if calib_head is not None and calib_head[0] in links:  # handeye.head of the calibration file
        mounts = [(calib_head[0], *calib_head[1]), (calib_head[0], *calib_head[2])]
    elif head["kind"] == "module":
        rel = cc.get_stereo_extrinsic("head_right") or ((DEFAULT_BASELINE, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        cx, cy, cz = head["centre"]
        left = ((cx, cy + 0.5 * rel[0][0], cz), _CAM_IN_XFWD_LINK)
        mounts = [(head["link"], *left), (head["link"], *cc.compose_pose(*left, *rel))]
    else:
        mounts = [(l, (0.0, 0.0, 0.0), _CAM_IN_XFWD_LINK) for l in head["links"]]
    rows = []
    for (eye, calib), (link, pos, quat) in zip(IMAGES["head"], mounts):
        intr = _intrinsics(calib)
        if intr is not None and link in links:
            rows.append({"eye": eye, "calibration": calib, **intr,
                         "mount": {"link": link, "pos": [float(v) for v in pos], "quat_xyzw": [float(v) for v in quat]}})
    if rows:
        out["head"] = rows
    # ---- wrists (Dex1 grippers)
    if end_effector == "dex1":
        cam_in_link = cc.rotmat_to_quat_xyzw([[0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]])
        for side in ("left", "right"):
            he = cc.get_handeye(f"{side}_arm", robot_asset=None)
            r1d = None
            if robot == "g1d" and cc.handeye_urdf_name(f"{side}_arm") != os.path.splitext(os.path.basename(urdf_path))[0]:
                # G1-D Dex1 without its own wrist calibration: the R1-D one (tasks/common_config/g1d_camera_configs.py)
                he, r1d = None, cc.dex1_wrist_from_r1d(side)
            if he is not None and he[0] in links:  # the hand-eye result of the calibration file
                link, pos, quat = he
            elif r1d is not None and f"{side}_dex1_base_link" in links:
                link, (pos, quat) = f"{side}_dex1_base_link", r1d
            elif m["wrist"] == "camera_link" and f"{side}_dex1_camera_link" in links:
                link, pos, quat = f"{side}_dex1_camera_link", _DEX1_LENS, cam_in_link
            elif f"{side}_dex1_base_link" in links:
                link = f"{side}_dex1_base_link"
                pos, quat = cc.compose_pose(_DEX1_CAMERA_IN_BASE[0], cc.rpy_to_quat_xyzw(*_DEX1_CAMERA_IN_BASE[1]), _DEX1_LENS, cam_in_link)
            else:
                continue
            intr = _intrinsics(f"{side}_wrist")
            if intr is not None:
                out[f"{side}_wrist"] = [{"eye": "mono", "calibration": f"{side}_wrist", **intr,
                                         "mount": {"link": link, "pos": [float(v) for v in pos], "quat_xyzw": [float(v) for v in quat]}}]
    return out


def _model(view: dict):
    d = view.get("distortion") or {}
    return str(d.get("model", "pinhole")), [float(d.get(k, 0.0)) for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")]


def distort(view: dict, pixels):
    """Ideal pinhole pixels [[u, v], ...] (same K, no lens distortion) -> the pixels of the real image (OpenCV
    pinhole model with rational radial + tangential terms, or the OpenCV fisheye model)."""
    import numpy as np

    pts = np.asarray(pixels, dtype=np.float64).reshape(-1, 2)
    K = np.asarray(view["K"], dtype=np.float64)
    model, (k1, k2, p1, p2, k3, k4, k5, k6) = _model(view)
    x, y = (pts[:, 0] - K[0, 2]) / K[0, 0], (pts[:, 1] - K[1, 2]) / K[1, 1]
    if model == "fisheye":
        d = view["distortion"]
        r = np.sqrt(x * x + y * y)
        th = np.arctan(r)
        thd = th * (1 + d.get("k1", 0.0) * th ** 2 + d.get("k2", 0.0) * th ** 4 + d.get("k3", 0.0) * th ** 6 + d.get("k4", 0.0) * th ** 8)
        s_ = np.where(r > 1e-9, thd / np.maximum(r, 1e-9), 1.0)
        xd, yd = x * s_, y * s_
    else:
        r2 = x * x + y * y
        rad = (1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3) / (1 + k4 * r2 + k5 * r2 ** 2 + k6 * r2 ** 3)
        xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return np.stack([xd * K[0, 0] + K[0, 2], yd * K[1, 1] + K[1, 2]], 1)


def undistort(view: dict, pixels):
    """Pixels [[u, v], ...] of a view's own image -> the pixels an ideal pinhole camera with the same K would see
    (the lens distortion of the calibration removed; solved by iteration, exact to a hundredth of a pixel)."""
    import numpy as np

    pts = np.asarray(pixels, dtype=np.float64).reshape(-1, 2)
    model, coeffs = _model(view)
    if not any(coeffs):
        if model != "fisheye":
            return pts
        # Even without polynomial distortion, fisheye radius is atan(pinhole radius).
        K = np.asarray(view["K"], dtype=np.float64)
        focal = np.array([K[0, 0], K[1, 1]])
        center = K[:2, 2]
        delta = pts - center
        theta = np.linalg.norm(delta / focal, axis=1)
        # Keep the center and rays outside the forward pinhole hemisphere unchanged.
        valid = (theta > 0) & (theta < np.pi / 2)
        und = pts.copy()
        und[valid] = center + delta[valid] * (np.tan(theta[valid]) / theta[valid])[:, None]
        return und
    und = pts.copy()
    for _ in range(100):  # fixed point: where must the ideal pixel be so that the lens puts it at `pts`?
        err = distort(view, und) - pts
        if not np.isfinite(err).all():
            break
        und -= np.clip(err, -60.0, 60.0)
        if float(np.abs(err).max()) < 1e-4:
            break
    return np.where(np.isfinite(und), und, pts)
