"""학습 알고리즘(PPO) 설정. 신경망 크기와 학습 속도는 Isaac Lab의 Spot 설정을 물려받는다."""

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlSymmetryCfg
from isaaclab_tasks.manager_based.locomotion.velocity.config.spot.agents.rsl_rl_ppo_cfg import SpotFlatPPORunnerCfg

from symmetry import add_mirrored


@configclass
class SpotStairsPPOCfg(SpotFlatPPORunnerCfg):
    experiment_name = "spot_stairs"
    save_interval = 100   # 이만큼 반복할 때마다 정책을 저장한다

    def __post_init__(self):
        super().__post_init__()
        # 모든 경험을 거울에 비친 것과 함께 배운다. 한쪽 다리만 편하게 쓰는 버릇(절뚝거림)이 생기지 않게 한다
        self.algorithm.symmetry_cfg = RslRlSymmetryCfg(use_data_augmentation=True, data_augmentation_func=add_mirrored)
