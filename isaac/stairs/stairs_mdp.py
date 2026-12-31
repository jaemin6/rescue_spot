"""계단 학습에 쓰는 우리 함수들. Isaac Lab에 없는 것만 둔다."""

import torch
from isaaclab.envs.mdp import UniformVelocityCommand
from isaaclab_tasks.manager_based.locomotion.velocity.mdp import terrain_levels_vel

SLOW_EVERY = 5   # 다섯 마리 중 한 마리는 느린 명령만 받는다


def is_slow(env_ids: torch.Tensor) -> torch.Tensor:
    """느린 명령을 받는 Spot인지. 번호로 정해서 모든 지형에 고르게 섞인다."""
    return env_ids % SLOW_EVERY == 0


class MixedVelocityCommand(UniformVelocityCommand):
    """대부분은 원래 명령을 받고, 일부는 제자리에서 돌거나 느리게 걷는 명령을 받는다.

    한 Spot에게 두 가지를 섞어 주면 멀리 가지 못해 계단 승급이 막히므로, 느린 Spot을 따로 정해 둔다.
    도는 빠르기는 원래처럼 목표 방향과의 차이에서 계산된다.
    """

    def _resample_command(self, env_ids):
        super()._resample_command(env_ids)
        ids = torch.as_tensor(env_ids, device=self.device)
        slow = ids[is_slow(ids)]
        random = lambda low, high: torch.empty(len(slow), device=self.device).uniform_(low, high)
        walking = random(0, 1) < 0.5   # 절반은 제자리에서 돌고, 절반은 느리게 걷는다
        self.vel_command_b[slow, 0] = random(0.0, 0.4) * walking
        self.vel_command_b[slow, 1] = random(-0.3, 0.3) * walking


def mixed_terrain_levels(env, env_ids) -> torch.Tensor:
    """승급을 정한다. 보통 Spot은 원래처럼 걸은 거리로, 느린 Spot은 보통 Spot 하나를 골라 그와 같은 줄로 간다.

    느린 Spot은 멀리 가지 못해 승급할 수 없다. 그대로 두면 낮은 계단에서만 도는 연습을 하게 된다.
    """
    terrain = env.scene.terrain
    ids = torch.as_tensor(env_ids, device=env.device)
    slow, normal = ids[is_slow(ids)], ids[~is_slow(ids)]
    if len(normal):
        terrain_levels_vel(env, normal)
    everyone = torch.arange(env.num_envs, device=env.device)
    others = everyone[~is_slow(everyone)]
    terrain.terrain_levels[slow] = terrain.terrain_levels[others[torch.randint(len(others), (len(slow),), device=env.device)]]
    terrain.env_origins[slow] = terrain.terrain_origins[terrain.terrain_levels[slow], terrain.terrain_types[slow]]
    return terrain.terrain_levels.float().mean()


def stair_height_level(env, env_ids, up: bool, step_height: tuple[float, float]) -> torch.Tensor:
    """지금 연습 중인 계단의 평균 높이(m)를 기록한다. 연습에는 영향을 주지 않는다.

    up이 True면 올라가는 계단, False면 내려가는 계단에 있는 Spot만 센다.
    맨 뒷줄까지 통과한 Spot은 아무 줄로나 돌아가므로, 평균은 최고 높이까지 가지 않는다.
    """
    terrain = env.scene.terrain
    # 올라가는 계단은 시작하는 가운데가 바깥보다 낮고, 내려가는 계단은 높다
    start = terrain.terrain_origins[-1, :, 2]
    wanted = start < -0.5 if up else start > 0.5
    levels = terrain.terrain_levels[wanted[terrain.terrain_types]].float()

    # 줄 번호를 계단 높이로 바꾼다 (줄마다 난이도가 고르게 나뉜다)
    low, high = step_height
    return low + (high - low) * (levels.mean() + 0.5) / terrain.terrain_origins.shape[0]


def feet_together_penalty(env, sensor_cfg) -> torch.Tensor:
    """네 발이 모두 떠 있거나 모두 닿아 있으면 1, 아니면 0. 걸으라는 명령을 받은 Spot만 센다.

    네 발로 함께 뛰면 거의 언제나 1이고, 대각선 두 발씩 번갈아 딛으면 0에 가깝다.
    """
    down = env.scene.sensors[sensor_cfg.name].data.current_contact_time[:, sensor_cfg.body_ids] > 0.0
    together = down.all(dim=1) | ~down.any(dim=1)
    moving = torch.norm(env.command_manager.get_command("base_velocity"), dim=1) > 0.0
    return (together & moving).float()
