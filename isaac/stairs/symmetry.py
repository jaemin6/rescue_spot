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
