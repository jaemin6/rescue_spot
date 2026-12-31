"""우리가 학습한 계단 정책으로 걷는 Spot.

평지 정책과 다른 점은 입력이다. 원래 입력 48개 뒤에 몸 둘레의 바닥 높이 187개를 붙인다.
바닥 높이는 시뮬레이터에서 바로 잰다. 실제 로봇이라면 LiDAR 지도에서 구해야 한다.
"""

from pathlib import Path

import carb
import numpy as np
from isaacsim.robot.policy.examples.robots import SpotFlatTerrainPolicy
from omni.physx import get_physx_scene_query_interface

POLICIES = Path(__file__).resolve().parent.parent / "policies"

# 학습할 때(stairs_env_cfg.py의 height_scanner)와 같은 간격과 순서: 뒤에서 앞으로 17개씩, 오른쪽에서 왼쪽으로 11줄
GRID_X, GRID_Y = np.meshgrid(np.linspace(-0.8, 0.8, 17), np.linspace(-0.5, 0.5, 11))
GRID = np.stack([GRID_X.ravel(), GRID_Y.ravel()], axis=1)
# 몸통보다 이만큼 위에서 아래로 쏜다 (m). 학습할 때는 20 m 위였지만, 건물에서는 위층 바닥에 먼저 맞는다
RAY_ABOVE = 0.5
RAY_LENGTH = 5.0
# 몸통보다 이만큼 위까지만 바닥으로 본다 (m). 난간이나 벽처럼 더 높은 것은 건너뛰고 그 아래 바닥을 잰다.
# 학습할 때 20 cm보다 높은 단을 본 적이 없어서, 난간이 입력에 들어오면 명령과 다르게 움직인다
GROUND_ABOVE = 0.05


class SpotStairsPolicy(SpotFlatTerrainPolicy):
    def __init__(self, prim_path, **kwargs):
        super().__init__(prim_path, **kwargs)
        self._prim_path = prim_path
        self._scene_query = get_physx_scene_query_interface()
        self.load_policy(str(POLICIES / "spot_stairs_policy.pt"), str(POLICIES / "spot_stairs_env.yaml"))

    def _ground_height(self, x, y, top):
        """(x, y)를 top 높이에서 내려다볼 때 처음 만나는 바닥의 높이. Spot 자신의 몸과 난간, 벽은 건너뛴다."""
        heights = []

        def on_hit(hit):
            own = hit.rigid_body.startswith(self._prim_path + "/")
            if not own and hit.position[2] < top - RAY_ABOVE + GROUND_ABOVE:
                heights.append(hit.position[2])
            return True   # 계속 찾는다

        self._scene_query.raycast_all(carb.Float3(x, y, top), carb.Float3(0.0, 0.0, -1.0), RAY_LENGTH, on_hit)
        return max(heights, default=top - RAY_LENGTH)

    def height_scan(self):
        """몸통 높이 - 바닥 높이 - 0.5 m, 187개. 평지에 서 있으면 0에 가깝고 앞에 높은 단이 있으면 음수다."""
        position, q = self.robot.get_world_pose()
        yaw = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        cos, sin = np.cos(yaw), np.sin(yaw)
        points = position[:2] + GRID @ np.array([[cos, sin], [-sin, cos]])
        top = float(position[2]) + RAY_ABOVE
        ground = np.array([self._ground_height(float(x), float(y), top) for x, y in points])
        return np.clip(position[2] - ground - 0.5, -1.0, 1.0)

    def _compute_observation(self, command):
        return np.concatenate([super()._compute_observation(command), self.height_scan()])
