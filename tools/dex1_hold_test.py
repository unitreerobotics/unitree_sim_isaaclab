"""G1-D Dex1: hold a 69 mm sphere during a 120 mm lift and opposite-hand contact.

Run with python tools/dex1_hold_test.py --device cuda --visualizer none (or --device cpu).
"""

import argparse
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ["PROJECT_ROOT"] = str(ROOT)
os.environ["UNITREE_CALIB_LIFT"] = "0.15"

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.assets import RigidObjectCfg
import isaaclab.sim as sim
from isaaclab.sensors import ContactSensorCfg
import tasks
from isaaclab_tasks.utils.parse_cfg import parse_env_cfg

parser = argparse.ArgumentParser(description=__doc__)
add_launcher_args(parser)
args = parser.parse_args()
task = "Isaac-Calib-Empty-G1D-Dex1-Joint"
cfg = parse_env_cfg(task, device=args.device, num_envs=1)
for name in vars(cfg.scene):
    if "camera" in name:
        setattr(cfg.scene, name, None)
cfg.sim.physics.solver_type = 0
cfg.sim.physics.max_position_iteration_count = 8
cfg.sim.physics.max_velocity_iteration_count = 4
cfg.sim.render_interval = 100000
if str(args.device).startswith("cuda"):
    cfg.sim.dt /= 2
    cfg.decimation *= 2

for side, sign in (("right", -1), ("left", 1)):
    sphere = RigidObjectCfg(
        prim_path=f"/World/envs/env_.*/{side}_sphere",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(1.0, sign * 0.3, 0.2)),
        spawn=sim.SphereCfg(
            radius=0.0345, mass_props=sim.MassPropertiesCfg(mass=0.12),
            collision_props=sim.CollisionPropertiesCfg(), rigid_props=sim.RigidBodyPropertiesCfg(),
            physics_material=sim.RigidBodyMaterialCfg(static_friction=1.0, dynamic_friction=1.0, restitution=0.0),
        ),
    )
    setattr(cfg.scene, f"{side}_sphere", sphere)
    for finger in (1, 2):
        setattr(cfg.scene, f"{side}_contact_{finger}", ContactSensorCfg(
            prim_path=f"/World/envs/env_.*/Robot/.*{side}_dex1_finger_link_{finger}",
            filter_prim_paths_expr=[sphere.prim_path],
        ))

with launch_simulation(cfg, args):
    import gymnasium as gym
    import torch
    from isaaclab.utils.math import quat_apply, quat_apply_inverse
    from action_provider.action_provider_g1d_dds import G1DDDSActionProvider

    env = gym.make(task, cfg=cfg).unwrapped
    env.reset()
    args.enable_dex1_dds = args.enable_dex3_dds = args.enable_inspire_dds = False
    provider = G1DDDSActionProvider(env, args)
    robot = env.scene["robot"]
    yaw = list(robot.data.joint_names).index("right_wrist_yaw_joint")
    bodies = list(robot.data.body_names)

    def frame(side):
        pose = robot.data.body_link_pose_w.torch[:, bodies.index(f"{side}_dex1_base_link")]
        quat = pose[:, 3:7]
        return pose[:, :3] + quat_apply(quat, pose.new_tensor([[0.11, 0.0, 0.0]])), quat

    def grasp(side, offset):
        center, quat = frame(side)
        pos = center + quat_apply(quat, center.new_tensor([[0.0, offset, 0.0]]))
        obj = env.scene[f"{side}_sphere"]
        obj.write_root_pose_to_sim_index(root_pose=torch.cat((pos, quat), dim=-1))
        obj.write_root_velocity_to_sim_index(root_velocity=pos.new_zeros(1, 6))
        provider._targets[provider._fingers[side]] = 0.0

    def contact(side):
        return min(env.scene[f"{side}_contact_{finger}"].data.normal_force_matrix_w.torch.norm().item()
                   for finger in (1, 2))

    assert abs(env.step_dt - 0.01) < 1e-8
    assert sum(prim.GetName() == "dex1_pad" for prim in env.scene.stage.Traverse()) == 4
    for _ in range(30):
        env.step(provider.get_action(env))
    grasp("right", 0.003)
    drift = peak_yaw = peak_delta = left_force = 0.0
    for step in range(1000):
        if step == 130:
            grasp("left", -0.003)
        if 50 <= step < 110:
            provider._lift_height += 0.002
        env.step(provider.get_action(env))
        if step < 45:
            continue
        center, quat = frame("right")
        ball = env.scene["right_sphere"].data.root_link_pose_w.torch[:, :3]
        local = quat_apply_inverse(quat, ball - center)
        if step == 45:
            reference = local.clone()
            initial_height = ball[0, 2].item()
        assert contact("right") > 0.05, f"lost grip at step {step}"
        jaws = robot.data.joint_pos.torch[0, provider._fingers["right"]]
        assert torch.isfinite(local).all() and torch.isfinite(jaws).all()
        drift = max(drift, (local - reference).norm().item())
        peak_delta = max(peak_delta, abs((jaws[0] - jaws[1]).item()))
        peak_yaw = max(peak_yaw, abs(robot.data.joint_vel.torch[0, yaw].item()))
        if step >= 130:
            left_force = max(left_force, contact("left"))
    lift = ball[0, 2].item() - initial_height
    print(f"TEST {args.device} dt={env.physics_dt} lift={lift:.4f} m drift={drift * 1000:.4f} mm "
          f"jaw_delta={peak_delta * 1000:.4f} mm yaw={peak_yaw:.4f} rad/s left_contact={left_force:.2f} N")
    assert lift > 0.10 and left_force > 1.0 and drift < 0.001 and peak_delta < 0.001 and peak_yaw < 1.0
    env.close()
