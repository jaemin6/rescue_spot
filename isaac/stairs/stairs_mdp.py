"""계단 학습에 쓰는 우리 함수들. Isaac Lab에 없는 것만 둔다."""

import torch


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
