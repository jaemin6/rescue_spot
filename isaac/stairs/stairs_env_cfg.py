"""계단 보행 학습 환경: 연습장, 입력, 보상을 정한다.

지금은 뼈대라서 Isaac Lab의 Spot 평지 환경을 그대로 물려받는다.
"""

from isaaclab.utils import configclass
from isaaclab_tasks.manager_based.locomotion.velocity.config.spot.flat_env_cfg import SpotFlatEnvCfg


@configclass
class SpotStairsEnvCfg(SpotFlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()

        # 2단계: 계단 연습장
        # 3단계: 발밑 높이 입력
        # 4단계: 계단에 맞는 보상
