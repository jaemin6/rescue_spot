"""계단 보행 학습 환경: 연습장, 입력, 보상을 정한다.

Isaac Lab의 Spot 평지 환경을 물려받아 바꿀 것만 적는다.
"""

import math

import isaaclab.terrains as terrain_gen
import isaaclab_tasks.manager_based.locomotion.velocity.mdp as mdp
from isaaclab.managers import CurriculumTermCfg, ObservationTermCfg, RewardTermCfg, SceneEntityCfg
from isaaclab.sensors import RayCasterCfg, patterns
from isaaclab.utils import configclass
from isaaclab_tasks.manager_based.locomotion.velocity.config.spot.flat_env_cfg import (
    SpotFlatEnvCfg,
    SpotObservationsCfg,
)

from stairs_mdp import MixedVelocityCommand, feet_together_penalty, mixed_terrain_levels, stair_height_level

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
class StairsObservationsCfg(SpotObservationsCfg):
    """원래 입력 48개 뒤에 몸 둘레의 바닥 높이 187개를 붙인다."""

    @configclass
    class PolicyCfg(SpotObservationsCfg.PolicyCfg):
        # 몸통 높이 - 바닥 높이 - 0.5 m. 평지에 서 있으면 0에 가깝고, 앞에 높은 단이 있으면 음수다
        height_scan = ObservationTermCfg(
            func=mdp.height_scan, params={"sensor_cfg": SceneEntityCfg("height_scanner")}, clip=(-1.0, 1.0))

    policy: PolicyCfg = PolicyCfg()


@configclass
class SpotStairsEnvCfg(SpotFlatEnvCfg):
    observations: StairsObservationsCfg = StairsObservationsCfg()

    def __post_init__(self):
        super().__post_init__()

        # 2단계: 계단 연습장
        # 칸의 절반(6 m) 넘게 걸어 나가면 다음 줄로 올라가고, 못 걸으면 쉬운 줄로 내려간다
        self.scene.terrain.terrain_generator = STAIRS_TERRAIN
        self.scene.terrain.max_init_terrain_level = 2   # 처음에는 쉬운 0~2번 줄에서 시작

        self.curriculum.terrain_levels = CurriculumTermCfg(func=mixed_terrain_levels)

        # 기록: 몇 cm 계단까지 올라갔는지 오르기와 내려가기를 나누어 본다
        self.curriculum.stairs_up_height = CurriculumTermCfg(
            func=stair_height_level, params={"up": True, "step_height": STEP_HEIGHT})
        self.curriculum.stairs_down_height = CurriculumTermCfg(
            func=stair_height_level, params={"up": False, "step_height": STEP_HEIGHT})

        # 명령: 우리 경로 추종과 비슷한 속도로, 정해진 방향을 향해 곧게 걷는다.
        # 원래 명령은 계속 돌게 해서 칸 밖으로 걸어 나가지 못한다
        command = self.commands.base_velocity
        command.class_type = MixedVelocityCommand   # 다섯 마리 중 한 마리는 제자리 회전과 느린 걸음을 연습한다
        command.heading_command = True
        command.rel_heading_envs = 1.0   # 모두 정해진 방향을 향한다. 계속 도는 명령은 제자리를 맴돌아 승급하지 못한다
        # 승급하려면 20초에 6 m, 곧 0.3 m/s보다 빨리 걸어야 하므로 그보다 느린 명령과 뒤로 걷는 명령은 뺀다
        command.ranges.lin_vel_x = (0.4, 1.2)
        command.ranges.lin_vel_y = (-0.3, 0.3)
        command.ranges.ang_vel_z = (-1.0, 1.0)
        command.ranges.heading = (-math.pi, math.pi)

        # 3단계: 발밑 높이 입력
        # 몸통 둘레 1.6 x 1.0 m를 10 cm 간격으로 내려다본다 (17 x 11 = 187개).
        # 몸이 기울어도 광선은 똑바로 아래로 쏘고, 방향(yaw)만 몸을 따라간다
        self.scene.height_scanner = RayCasterCfg(
            prim_path="{ENV_REGEX_NS}/Robot/body",
            offset=RayCasterCfg.OffsetCfg(pos=(0.0, 0.0, 20.0)),
            ray_alignment="yaw",
            pattern_cfg=patterns.GridPatternCfg(resolution=0.1, size=[1.6, 1.0]),
            mesh_prim_paths=["/World/ground"],
            update_period=self.decimation * self.sim.dt,
        )

        # 4단계: 걸음새 보상
        # 네 발로 통통 뛰어도 원래 걸음새 보상을 10점 중 8점 받는다. 뛰는 만큼 벌점을 주어 걷는 쪽이 확실히 유리하게 한다
        self.rewards.feet_together = RewardTermCfg(
            func=feet_together_penalty, weight=-5.0,
            params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_foot")})
