"""계단 보행 학습 환경: 연습장, 입력, 보상을 정한다.

Isaac Lab의 Spot 평지 환경을 물려받아 바꿀 것만 적는다.
"""

import math

import isaaclab.terrains as terrain_gen
from isaaclab.utils import configclass
from isaaclab_tasks.manager_based.locomotion.velocity.config.spot.flat_env_cfg import SpotFlatEnvCfg

# 우리 맵의 계단: 한 단의 높이 17.5 cm, 깊이 30 cm
STEP_HEIGHT = (0.05, 0.20)   # 가장 쉬운 줄과 가장 어려운 줄의 계단 높이 (m)
STEP_DEPTH = 0.3             # 계단 깊이 (m)

# 한 칸이 12 x 12 m인 연습장. Spot은 칸 가운데의 3 m 평평한 곳에서 시작한다.
# 줄(row)이 뒤로 갈수록 어렵고, 열(col)마다 지형의 종류가 다르다.
stairs = dict(step_height_range=STEP_HEIGHT, step_width=STEP_DEPTH, platform_width=3.0, border_width=1.0, holes=False)
STAIRS_TERRAIN = terrain_gen.TerrainGeneratorCfg(
    size=(12.0, 12.0),
    border_width=20.0,
    num_rows=10,
    num_cols=20,
    horizontal_scale=0.1,
    vertical_scale=0.005,
    slope_threshold=0.75,
    curriculum=True,
    sub_terrains={
        # 가운데가 낮다: 어느 쪽으로 걸어도 13단을 올라간다
        "stairs_up": terrain_gen.MeshInvertedPyramidStairsTerrainCfg(proportion=0.5, **stairs),
        # 가운데가 높다: 어느 쪽으로 걸어도 13단을 내려간다
        "stairs_down": terrain_gen.MeshPyramidStairsTerrainCfg(proportion=0.2, **stairs),
        # 평지와 작은 요철: 원래의 걸음을 잊지 않게 한다
        "flat": terrain_gen.MeshPlaneTerrainCfg(proportion=0.15),
        "rough": terrain_gen.HfRandomUniformTerrainCfg(
            proportion=0.15, noise_range=(0.02, 0.05), noise_step=0.02, border_width=0.25),
    },
)


@configclass
class SpotStairsEnvCfg(SpotFlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()

        # 2단계: 계단 연습장
        # 칸의 절반(6 m) 넘게 걸어 나가면 다음 줄로 올라가고, 못 걸으면 쉬운 줄로 내려간다
        self.scene.terrain.terrain_generator = STAIRS_TERRAIN
        self.scene.terrain.max_init_terrain_level = 2   # 처음에는 쉬운 0~2번 줄에서 시작

        # 명령: 우리 경로 추종과 비슷한 속도로, 정해진 방향을 향해 곧게 걷는다.
        # 원래 명령은 계속 돌게 해서 칸 밖으로 걸어 나가지 못한다
        command = self.commands.base_velocity
        command.heading_command = True
        command.rel_heading_envs = 0.8   # 나머지 20%는 도는 속도를 직접 받는다
        command.ranges.lin_vel_x = (-0.5, 1.2)
        command.ranges.lin_vel_y = (-0.3, 0.3)
        command.ranges.ang_vel_z = (-1.0, 1.0)
        command.ranges.heading = (-math.pi, math.pi)

        # 3단계: 발밑 높이 입력
        # 4단계: 계단에 맞는 보상
