# 相机内外参（标定文件）

[English](camera_calibration.md) | 中文 · [返回 README](../README_zh-CN.md)

仿真中的头部双目相机和腕部相机按**真机的标定结果**构建：同样的内参与镜头畸变、同样的双目间距、同样的头部和腕部相机安装位置。所以仿真图像和真机图像几何一致，Agent 用同一套参数把像素换算成三维点（`get_camera_image(info=true)`、`locate_point`），仿真和真机通用。

标定结果保存在一个 JSON 文件里（`uniclib_calibration` 格式）。仓库的 `calib/` 目录里为每个机器人系列放了一个默认文件。

## 如何标定

用标定工具 [uni_calib](https://github.com/unitreerobotics/uni_calib) 在真机上标定，按它的说明完成：

1. 各相机的**内参**（头部左右眼、左右腕部相机）；
2. 头部**双目外参**（右眼相对左眼）；
3. 左右腕部相机的**手眼标定**（eye-in-hand：相机相对手腕连杆）；
4. 头部相机的**安装位置**（eye-to-hand：头部相机相对头部连杆）。

uni_calib 导出的 `uniclib_calibration` 文件可以直接用，不需要转换。

## 指定使用哪个文件

每个机器人系列有一个默认文件（仓库的 `calib/` 目录）：

| 机器人 | 默认文件 |
|---|---|
| G1 29 自由度（`g129`）、G1-D（`g1d`） | `calib/uniclib_calibration_g1_d.json` |
| R1-A7-D（`r1a7d`）、R1-7A（`r17a`） | `calib/uniclib_calibration_r1_d.json` |
| H2-D（`h2d`）、H1-2（`h1_2`） | `calib/uniclib_calibration_h2_d.json` |

选择规则（启动仿真、`sim_main.py` 和启动器的相机模型使用同一规则）：

1. 指定的文件（启动仿真页的“相机标定文件”、`sim_main.py --camera_calib`，或环境变量 `UNITREE_CAMERA_CALIB`）存在、格式正确，并且**包含该机器人需要的全部内容** → 使用它。相对路径相对于项目根目录（本仓库），与从哪个目录启动无关。
2. 否则（没有指定、文件不存在、格式错误或不完整）→ **整个使用**上表中该机器人的默认文件，不与指定文件逐项混用。

每次启动都按当次的机器人重新选择：启动器把指定的文件用 `--camera_calib` 传给仿真，不会把上一次启动（另一台机器人）选中的文件带过去。

“需要的全部内容”：四个相机 `head_left`、`head_right`、`left_wrist`、`right_wrist` 各有可用的内参（`fx`、`fy`、`cx`、`cy`、`image_size`）；`extrinsics.head_stereo` 包含 `head_left` 和 `head_right` 的 `rvec` / `tvec`；`handeye.left_arm`、`handeye.right_arm` 可用且有 `T_wrist_cam`。缺少任何一项即视为不完整。

启动日志会说明选择的结果，例如：

```
[camera_calibration] incomplete (intrinsics.head_right); using the default uniclib_calibration_h2_d.json for 'h2d'
[camera_calibration] using /…/calib/uniclib_calibration_h2_d.json
```

修改文件后需要重启仿真才生效。

## 文件内容

所有相机坐标系都是 OpenCV 约定（x 向右、y 向下、z 向前）。

| 字段 | 内容 | 仿真中的用途 |
|---|---|---|
| `intrinsics.<相机>` | `head_left`、`head_right`、`left_wrist`、`right_wrist` 各一项：`camera_model`（Pinhole / 鱼眼）、`image_size` [高, 宽]、`intrinsic` 中的 `fx fy cx cy` 与畸变 `k1 k2 p1 p2 k3`；`rms_px` / `p95_px` 为重投影误差 | 相机分辨率、焦距、主点和镜头畸变 |
| `extrinsics.head_stereo` | 参考相机 `head_left`；`cameras[]` 中每只眼的 `rvec`（旋转向量）/ `tvec`（**毫米**）：`p_左眼 = R(rvec) · p_该眼 + tvec` | 右眼相对左眼的位置和朝向（双目间距） |
| `handeye.left_arm` / `right_arm` | eye-in-hand：`camera`、`reference_link`（手腕连杆，如 `left_wrist_yaw_link`）、`T_wrist_cam`（4×4，平移单位**米**）：`p_手腕 = T_wrist_cam · p_相机`；`urdf.name` 为标定时使用的机器人模型 | 腕部相机在手腕连杆上的安装位姿 |
| `handeye.head` | eye-to-hand：`parent_link`（头部连杆，如 `head_link`、`head_yaw_link`）、`T_link_cam` / `T_link_cam_right`（4×4，米）：左 / 右头部相机在该连杆中的位姿 | 头部相机的安装位姿（没有时：机器人模型自带的头部相机，右眼按双目外参） |
| `usable` | 每一项都可以有；`false` 表示该项不可用 | 不可用的项按下文回退 |
| `notes` | uni_calib 写入的格式说明 | — |

`joint_offsets_rad`（真机编码器零位偏差）不会用于仿真：仿真关节零位是精确的。

## 各机器人使用了哪些项

所有机器人的相机位置都取自选中的文件，不管它是用哪个机器人模型标定的（不检查 `urdf.name`）；只有某项缺失 / 不可用、或它的连杆不在模型中时，才回退到机器人模型自带的相机安装位置。

| 机器人 | 内参 | 头部相机 | 腕部相机 |
|---|---|---|---|
| G1-D | 头部、腕部 | `handeye.head` | Dex1：文件中的手眼结果是 G1-D Dex1（`g1_d_with_dex1_1`）标定的就用它，否则用 **R1-D** 的腕部标定（`calib/uniclib_calibration_r1_d.json`；同一款 Dex1-1 夹爪，按相机在 `<side>_dex1_base_link` 中的位姿安装），都没有时用 URDF 的相机连杆。Dex3：文件中的手眼结果 |
| R1-A7-D | 头部、腕部 | `handeye.head` | 手眼 |
| H2-D | 头部、腕部 | `handeye.head` | 手眼 |
| G1 29 自由度、H1-2 | 头部、腕部 | `handeye.head` 的连杆在模型中时用它，否则用模型的头部相机 + 双目外参 | 手眼（连杆在模型中时） |
| R1-7A | 前视相机（固定在场景中，用 `head_left` 内参）、腕部 | — （没有头部双目） | 夹爪的相机连杆 |

## 不匹配时的回退

文件本身被选中后，仍有以下情况在机器人层面逐项处理：

| 情况 | 仿真的做法 |
|---|---|
| 手眼或头部结果的 `reference_link` / `parent_link` 不在模型中 | 该项不使用，相机放在模型自带的安装位置；日志提示 `... not in the robot asset ...: not used` |
| 畸变很强（如腕部相机 k1 ≈ −0.4），多项式在图像角落折返 | 保持针孔模型和 fx、fy、cx、cy、p1、p2 不变，只把径向畸变重新拟合为单调的有理形式，在标定可信区域内与原结果一致 |

## 相关

- 图像服务与端口：[命令行、DDS 与数据](command_line_zh.md#2-相机与图像服务)
- 代码：`tasks/common_config/camera_calibration.py`（选择文件、读取与回退）、`tasks/common_config/*camera_configs.py`（各机器人的相机安装）、`launcher/camera_model.py`（Agent 使用的相机模型）
