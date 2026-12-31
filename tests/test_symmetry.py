"""왼쪽과 오른쪽을 뒤집는 함수를 확인한다. 시뮬레이터 없이 돌린다.

사용법: ~/isaac-sim/python.sh ~/rescue_spot/tests/test_symmetry.py
"""

import sys
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "isaac" / "stairs"))
from symmetry import mirror_joints

NAMES = [f"{leg}_{joint}" for joint in ("hx", "hy", "kn") for leg in ("fl", "fr", "hl", "hr")]


def test_joints():
    pose = torch.zeros(12)
    pose[NAMES.index("fl_hx")], pose[NAMES.index("fl_kn")], pose[NAMES.index("hr_hy")] = 0.3, -1.2, 0.7
    seen = mirror_joints(pose, NAMES)
    assert seen[NAMES.index("fr_hx")] == -pose[NAMES.index("fl_hx")]   # 왼쪽으로 벌린 다리는 오른쪽으로 벌린 다리가 된다
    assert seen[NAMES.index("fr_kn")] == pose[NAMES.index("fl_kn")]
    assert seen[NAMES.index("hl_hy")] == pose[NAMES.index("hr_hy")]
    assert seen.count_nonzero() == 3

    many = torch.randn(100, 12)
    assert torch.equal(mirror_joints(mirror_joints(many, NAMES), NAMES), many)   # 두 번 뒤집으면 원래대로


for name, test in list(globals().items()):
    if name.startswith("test_"):
        test()
        print(f"통과: {name}")
