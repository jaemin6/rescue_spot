"""왼쪽과 오른쪽을 뒤집는다. 거울에 비친 상황에서도 똑같이 걷도록 가르쳐 절뚝거림을 없애는 데 쓴다."""

import torch


def mirror_joints(values: torch.Tensor, names: list[str]) -> torch.Tensor:
    """관절 값 12개의 왼쪽과 오른쪽을 바꾼다. 각도, 속도, 정책의 출력에 모두 쓴다.

    이름은 fl_hx처럼 다리(앞뒤 f/h, 좌우 l/r)와 관절로 되어 있다. 짝은 이름으로 찾으므로 순서가 달라도 된다.
    hx는 다리를 옆으로 벌리는 관절이라 거울에 비치면 방향도 반대가 된다.
    """
    other = {"l": "r", "r": "l"}
    partner = [names.index(name[0] + other[name[1]] + name[2:]) for name in names]
    sign = torch.tensor([-1.0 if name.endswith("hx") else 1.0 for name in names], device=values.device)
    return values[..., partner] * sign


# 바닥 높이를 재는 격자: 뒤에서 앞으로 17개씩, 오른쪽에서 왼쪽으로 11줄 (stairs_env_cfg.py의 height_scanner)
SCAN_ROWS, SCAN_COLS = 11, 17


def mirror_observation(obs: torch.Tensor, names: list[str]) -> torch.Tensor:
    """정책의 입력 235개를 거울에 비친 상황의 입력으로 바꾼다. 순서는 StairsObservationsCfg와 같다."""
    velocity, spin, gravity, command, position, speed, action, scan = obs.split([3, 3, 3, 3, 12, 12, 12, 187], dim=-1)
    sign = lambda *signs: torch.tensor(signs, device=obs.device)
    return torch.cat([
        velocity * sign(1.0, -1.0, 1.0),   # 왼쪽으로 가는 속도만 반대가 된다
        spin * sign(-1.0, 1.0, -1.0),      # 옆으로 구르기와 좌우로 돌기가 반대가 된다. 앞뒤로 끄덕이기는 그대로다
        gravity * sign(1.0, -1.0, 1.0),
        command * sign(1.0, -1.0, -1.0),   # 앞 속도, 왼쪽 속도, 왼쪽으로 돌기
        mirror_joints(position, names),
        mirror_joints(speed, names),
        mirror_joints(action, names),
        scan.unflatten(-1, (SCAN_ROWS, SCAN_COLS)).flip(-2).flatten(-2),   # 오른쪽 줄과 왼쪽 줄을 바꾼다
    ], dim=-1)


def add_mirrored(env, obs=None, actions=None):
    """경험 뒤에 거울에 비친 경험을 붙여 두 배로 만든다. 학습 라이브러리(rsl_rl)가 신경망을 고칠 때마다 부른다."""
    names = env.unwrapped.scene["robot"].joint_names
    if obs is not None:
        count = obs.batch_size[0]
        obs = obs.repeat(2)
        obs["policy"][count:] = mirror_observation(obs["policy"][:count], names)
    if actions is not None:
        actions = torch.cat([actions, mirror_joints(actions, names)])
    return obs, actions
