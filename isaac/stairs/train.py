"""계단 보행을 학습한다. 많은 Spot이 동시에 연습하고, 그 경험으로 신경망을 고친다.

사용법: ~/IsaacLab/isaaclab.sh -p ~/rescue_spot/isaac/stairs/train.py --headless --num_envs 1024 --iterations 10
저장: logs/stairs/<날짜_시각>/model_<반복>.pt
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--num_envs", type=int, default=1024, help="동시에 연습하는 Spot의 수")
parser.add_argument("--iterations", type=int, default=10, help="학습을 반복하는 횟수")
parser.add_argument("--seed", type=int, default=42)
AppLauncher.add_app_launcher_args(parser)   # --headless, --device 등
args = parser.parse_args()

# 시뮬레이터를 켠 뒤에야 아래 모듈을 불러올 수 있다
simulation_app = AppLauncher(args).app

import importlib.metadata
from datetime import datetime
from pathlib import Path

from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.utils.io import dump_yaml
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg
from rsl_rl.runners import OnPolicyRunner

from ppo_cfg import SpotStairsPPOCfg
from stairs_env_cfg import SpotStairsEnvCfg

LOGS = Path(__file__).resolve().parent.parent.parent / "logs" / "stairs"


def main():
    # 환경
    env_cfg = SpotStairsEnvCfg()
    env_cfg.scene.num_envs = args.num_envs
    env_cfg.seed = args.seed
    env_cfg.sim.device = args.device

    # 학습 알고리즘. 설치된 rsl_rl 버전에 맞게 옛 설정 이름을 바꿔 준다
    agent_cfg = SpotStairsPPOCfg()
    agent_cfg.seed = args.seed
    agent_cfg.device = args.device
    agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, importlib.metadata.version("rsl-rl-lib"))

    log_dir = LOGS / datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    env = RslRlVecEnvWrapper(ManagerBasedRLEnv(cfg=env_cfg), clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=str(log_dir), device=agent_cfg.device)

    # 나중에 같은 조건으로 되돌아갈 수 있게 설정을 남긴다
    dump_yaml(str(log_dir / "params" / "env.yaml"), env_cfg)
    dump_yaml(str(log_dir / "params" / "agent.yaml"), agent_cfg)

    runner.learn(num_learning_iterations=args.iterations, init_at_random_ep_len=True)
    print(f"[rescue_spot] 저장: {log_dir}", flush=True)
    env.close()


main()
simulation_app.close()
