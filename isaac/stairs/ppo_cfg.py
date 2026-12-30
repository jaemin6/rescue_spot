"""학습 알고리즘(PPO) 설정. 신경망 크기와 학습 속도는 Isaac Lab의 Spot 설정을 물려받는다."""

from isaaclab.utils import configclass
from isaaclab_tasks.manager_based.locomotion.velocity.config.spot.agents.rsl_rl_ppo_cfg import SpotFlatPPORunnerCfg


@configclass
class SpotStairsPPOCfg(SpotFlatPPORunnerCfg):
    experiment_name = "spot_stairs"
    save_interval = 100   # 이만큼 반복할 때마다 정책을 저장한다
