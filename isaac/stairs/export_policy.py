"""학습 결과에서 걷는 신경망만 꺼내 Isaac Sim에서 쓸 수 있는 파일로 저장한다.

사용법: ~/IsaacLab/isaaclab.sh -p ~/rescue_spot/isaac/stairs/export_policy.py <model_*.pt>
저장: isaac/policies/spot_stairs_policy.pt (신경망), spot_stairs_env.yaml (관절 힘과 기본자세 등 학습할 때의 설정)

model_*.pt에는 채점하는 신경망(critic)과 학습용 기록도 들어 있는데, 걷는 데는 필요 없다.
"""

import argparse
import shutil
from pathlib import Path

import torch
from torch import nn

POLICIES = Path(__file__).resolve().parent.parent / "policies"


def build_actor(weights: dict) -> nn.Sequential:
    """저장된 가중치의 크기를 보고 같은 모양의 신경망을 만든다. 층 사이에는 ELU가 들어간다."""
    layers = []
    names = sorted((n for n in weights if n.startswith("mlp.") and n.endswith(".weight")), key=lambda n: int(n.split(".")[1]))
    for name in names:
        outputs, inputs = weights[name].shape
        layers += [nn.Linear(inputs, outputs), nn.ELU()]
    actor = nn.Sequential(*layers[:-1])   # 마지막 층은 관절 명령을 그대로 내보낸다
    actor.load_state_dict({n.removeprefix("mlp."): w for n, w in weights.items() if n.startswith("mlp.")})
    return actor.eval()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("model", type=Path)
    model = parser.parse_args().model

    actor = build_actor(torch.load(model, map_location="cpu", weights_only=True)["actor_state_dict"])
    torch.jit.script(actor).save(str(POLICIES / "spot_stairs_policy.pt"))
    shutil.copy(model.parent / "params" / "env.yaml", POLICIES / "spot_stairs_env.yaml")
    print(f"입력 {actor[0].in_features}개, 출력 {actor[-1].out_features}개 -> {POLICIES}")


main()
