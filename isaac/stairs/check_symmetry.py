"""mirror_observation()이 맞는지 시뮬레이터에서 확인한다.

사용법: ~/IsaacLab/isaaclab.sh -p ~/rescue_spot/isaac/stairs/check_symmetry.py --headless

계단 연습장에 Spot을 두 마리씩 짝지어, 서로 거울에 비친 자세와 속도로 세운다.
한 마리의 입력을 뒤집었을 때 짝의 입력과 같아야 한다.
몸이 계단에 닿으면 튕기거나 처음 자리로 돌아가 짝이 어긋나므로, 닿은 짝은 뺀다.
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
simulation_app = AppLauncher(args).app

import torch
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.utils.math import quat_from_euler_xyz

from stairs_env_cfg import SpotStairsEnvCfg
from symmetry import mirror_joints, mirror_observation

PAIRS = 200
PARTS = {"속도": 3, "회전": 3, "중력": 3, "명령": 3, "관절 각도": 12, "관절 속도": 12, "지난 출력": 12, "바닥 높이": 187}


def quiet_env() -> ManagerBasedRLEnv:
    """짝끼리 다를 이유가 없도록 무작위 요소를 모두 뺀다."""
    cfg = SpotStairsEnvCfg()
    cfg.scene.num_envs = 2 * PAIRS
    for name in ("physics_material", "add_base_mass", "base_external_force_torque", "push_robot"):
        if hasattr(cfg.events, name):
            setattr(cfg.events, name, None)
    for actuator in cfg.scene.robot.actuators.values():
        actuator.min_delay = actuator.max_delay = 0
    return ManagerBasedRLEnv(cfg=cfg)


def main():
    env = quiet_env()
    env.reset()
    robot, terrain, device = env.scene["robot"], env.scene.terrain, env.device
    between = lambda low, high, *size: low + (high - low) * torch.rand(*size, device=device)
    flip = torch.tensor([1.0, -1.0, 1.0], device=device)

    # 짝은 같은 칸에 선다. 울퉁불퉁한 지형은 좌우가 같지 않으므로 계단에만 세운다
    stairs = (terrain.terrain_origins[-1, :, 2].abs() > 0.5).nonzero().flatten()
    column = stairs[torch.randint(len(stairs), (PAIRS,), device=device)]
    row = torch.randint(terrain.terrain_origins.shape[0], (PAIRS,), device=device)
    origin = terrain.terrain_origins[row, column]

    # 한 마리는 아무 자세로, 짝은 그 자세를 거울에 비친 대로 세운다
    offset = torch.cat([between(-2.2, 2.2, PAIRS, 2), between(0.9, 1.1, PAIRS, 1)], dim=1)
    roll, pitch, yaw = between(-0.3, 0.3, 3, PAIRS)
    yaw = yaw * 5
    moving, spinning = between(-1, 1, PAIRS, 3), between(-1, 1, PAIRS, 3)
    joints = robot.data.default_joint_pos[:PAIRS] + between(-0.3, 0.3, PAIRS, 12)
    joint_speed, action = between(-2, 2, PAIRS, 12), between(-1, 1, PAIRS, 12)
    names = robot.joint_names
    print(f"[대칭] 관절 순서 {names}", flush=True)

    both = lambda a, b: torch.cat([a, b])
    robot.write_root_pose_to_sim(torch.cat([
        both(origin + offset, origin + offset * flip),
        both(quat_from_euler_xyz(roll, pitch, yaw), quat_from_euler_xyz(-roll, pitch, -yaw))], dim=1))
    robot.write_root_velocity_to_sim(torch.cat([both(moving, moving * flip), both(spinning, -spinning * flip)], dim=1))
    robot.write_joint_state_to_sim(both(joints, mirror_joints(joints, names)), both(joint_speed, mirror_joints(joint_speed, names)))
    command = env.command_manager.get_term("base_velocity")
    command.time_left[:] = 1e6
    command.is_standing_env[:] = False
    side, heading = between(-0.3, 0.3, PAIRS), between(-3, 3, PAIRS)
    command.vel_command_b[:, 0], command.vel_command_b[:, 1] = 0.6, both(side, -side)
    command.heading_target[:] = both(heading, -heading)

    obs = env.step(both(action, mirror_joints(action, names)))[0]["policy"]
    force = env.scene["contact_forces"].data.net_forces_w_history.norm(dim=-1).amax(dim=(1, 2))
    free = (force[:PAIRS] == 0) & (force[PAIRS:] == 0)
    print(f"[대칭] {PAIRS}쌍 중 계단에 닿지 않은 {int(free.sum())}쌍을 비교한다", flush=True)
    one, two = obs[:PAIRS][free], obs[PAIRS:][free]
    error = (mirror_observation(one, names) - two).abs()
    plain = (one - two).abs()   # 뒤집지 않으면 얼마나 다른지
    for (name, size), e, p in zip(PARTS.items(), error.split(list(PARTS.values()), 1), plain.split(list(PARTS.values()), 1)):
        print(f"[대칭] {name:6s} {size:3d}개: 차이 평균 {e.mean():.4f}, 최대 {e.max():.4f}, 0.02 넘는 값 {(e > 0.02).float().mean() * 100:.1f}%"
              f"  (뒤집지 않으면 평균 {p.mean():.4f})", flush=True)
    env.close()


main()
simulation_app.close()
