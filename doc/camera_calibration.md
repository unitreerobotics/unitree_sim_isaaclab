# Camera intrinsics and extrinsics (calibration file)

English | [中文](camera_calibration_zh.md) · [Back to README](../README.md)

The simulated head stereo camera and wrist cameras are built from the **real robot's calibration**: the same intrinsics and lens distortion, the same stereo baseline, the same head and wrist camera mounting. Simulated and real images therefore have the same geometry, and agents use one set of parameters to turn pixels into 3D points (`get_camera_image(info=true)`, `locate_point`) on both.

The calibration is stored in one JSON file (`uniclib_calibration` format). The repository's `calib/` folder holds one default file per robot family.

## How to calibrate

Calibrate the real robot with [uni_calib](https://github.com/unitreerobotics/uni_calib), following its instructions:

1. the **intrinsics** of each camera (head left / right eye, left / right wrist camera);
2. the head **stereo extrinsic** (right eye relative to the left eye);
3. the **hand-eye** calibration of the left / right wrist camera (eye-in-hand: camera relative to the wrist link);
4. the **head camera mount** (eye-to-hand: head cameras relative to the head link).

The `uniclib_calibration` file exported by uni_calib is used as is, no conversion needed.

## Choosing the file

Each robot family has a default file in the repository's `calib/` folder:

| Robot | Default file |
|---|---|
| G1 29-DoF (`g129`), G1-D (`g1d`) | `calib/uniclib_calibration_g1_d.json` |
| R1-A7-D (`r1a7d`), R1-7A (`r17a`) | `calib/uniclib_calibration_r1_d.json` |
| H2-D (`h2d`), H1-2 (`h1_2`) | `calib/uniclib_calibration_h2_d.json` |

Selection rule (the launch page, `sim_main.py` and the launcher's camera model use the same rule):

1. The requested file (the launch page's "Camera calibration file", `sim_main.py --camera_calib`, or the environment variable `UNITREE_CAMERA_CALIB`) exists, has the right format and **contains everything the robot needs** → it is used. Relative paths are relative to the project root (this repository), not to the directory the simulator is started from.
2. Otherwise (none given, file missing, wrong format or incomplete) → the **whole** default file of the robot's family is used; the requested file is never mixed with it entry by entry.

Every launch chooses anew for its own robot: the launcher passes the requested file to the simulator as `--camera_calib` and never hands on the file a previous launch (of another robot) chose.

"Everything the robot needs": the four cameras `head_left`, `head_right`, `left_wrist`, `right_wrist` each have usable intrinsics (`fx`, `fy`, `cx`, `cy`, `image_size`); `extrinsics.head_stereo` contains `rvec` / `tvec` for `head_left` and `head_right`; `handeye.left_arm` and `handeye.right_arm` are usable and have `T_wrist_cam`. A missing item makes the file incomplete.

The simulator log states the choice, for example:

```
[camera_calibration] incomplete (intrinsics.head_right); using the default uniclib_calibration_h2_d.json for 'h2d'
[camera_calibration] using /…/calib/uniclib_calibration_h2_d.json
```

Restart the simulation after changing the file to apply it.

## Contents

All camera frames follow the OpenCV convention (x right, y down, z forward).

| Field | Content | Used for |
|---|---|---|
| `intrinsics.<camera>` | One entry each for `head_left`, `head_right`, `left_wrist`, `right_wrist`: `camera_model` (Pinhole / fisheye), `image_size` [height, width], `fx fy cx cy` and distortion `k1 k2 p1 p2 k3` in `intrinsic`; `rms_px` / `p95_px` are reprojection errors | Resolution, focal length, principal point and lens distortion of the camera |
| `extrinsics.head_stereo` | Reference camera `head_left`; `rvec` (rotation vector) / `tvec` (**millimetres**) of each eye in `cameras[]`: `p_left = R(rvec) · p_eye + tvec` | Position and orientation of the right eye relative to the left eye (stereo baseline) |
| `handeye.left_arm` / `right_arm` | Eye-in-hand: `camera`, `reference_link` (wrist link, e.g. `left_wrist_yaw_link`), `T_wrist_cam` (4×4, translation in **metres**): `p_wrist = T_wrist_cam · p_cam`; `urdf.name` is the robot model used for the calibration | Mounting pose of the wrist camera on the wrist link |
| `handeye.head` | Eye-to-hand: `parent_link` (head link, e.g. `head_link`, `head_yaw_link`), `T_link_cam` / `T_link_cam_right` (4×4, metres): pose of the left / right head camera in that link | Mounting pose of the head cameras (without it: the robot model's head camera, right eye by the stereo extrinsic) |
| `usable` | May be present on every entry; `false` marks it unusable | Unusable entries fall back as below |
| `notes` | Format notes written by uni_calib | — |

`joint_offsets_rad` (encoder zero offsets of the real robot) is not applied in the simulation: the simulated joint zeros are exact.

## Which entries each robot uses

Every robot takes all camera positions from the chosen file, whatever robot model it was calibrated with (`urdf.name` is not checked); the robot model's own camera mount is only the fallback for a missing / unusable entry or a link the model does not have.

| Robot | Intrinsics | Head cameras | Wrist cameras |
|---|---|---|---|
| G1-D | head, wrist | `handeye.head` | Dex1: the file's hand-eye if it was calibrated with a G1-D Dex1 (`g1_d_with_dex1_1`), otherwise the **R1-D** wrist calibration (`calib/uniclib_calibration_r1_d.json`; same Dex1-1 gripper, applied as the camera pose in `<side>_dex1_base_link`), otherwise the URDF camera link. Dex3: the file's hand-eye |
| R1-A7-D | head, wrist | `handeye.head` | hand-eye |
| H2-D | head, wrist | `handeye.head` | hand-eye |
| G1 29-DoF, H1-2 | head, wrist | `handeye.head` if its link is in the model, else the model's head camera + stereo extrinsic | hand-eye if its link is in the model |
| R1-7A | front camera (fixed in the scene, `head_left` intrinsics), wrist | — (no head stereo) | the gripper's camera link |

## Mismatches after the file is chosen

Once a file is chosen, these cases are still handled entry by entry on the robot side:

| Case | What the simulator does |
|---|---|
| `reference_link` / `parent_link` of a hand-eye or head result not in the model | Not used; the camera sits at the model's own camera mount; log `... not in the robot asset ...: not used` |
| Very strong distortion (e.g. wrist cameras, k1 ≈ −0.4) whose polynomial folds back in the image corners | The pinhole model and fx, fy, cx, cy, p1, p2 are kept; only the radial distortion is re-fitted in a monotonic rational form that matches the calibration in its trustworthy region |

## See also

- Image server and ports: [Command line, DDS and data](command_line.md#2-cameras-and-image-server)
- Code: `tasks/common_config/camera_calibration.py` (choosing the file, loading and fallbacks), `tasks/common_config/*camera_configs.py` (camera mounts per robot), `launcher/camera_model.py` (camera model used by agents)
