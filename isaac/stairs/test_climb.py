"""학습된 정책이 몇 cm 계단까지 오르내리는지 시험한다. 정책은 바뀌지 않는다.

사용법: ~/IsaacLab/isaaclab.sh -p ~/rescue_spot/isaac/stairs/test_climb.py --headless --policy <model_*.pt>
        --policy를 빼면 가장 최근에 학습한 정책을 시험한다.

Spot을 지형과 계단 높이마다 나누어 세우고, 모두 같은 속도로 똑바로 걷게 한다.
  통과: 18초 안에 5.7 m를 갔다 (계단 13단을 모두 지난 거리)
  넘어짐: 몸통이나 다리가 바닥에 닿았다
  못 감: 넘어지지는 않았지만 시간 안에 가지 못했다
"""

import argparse
from pathlib import Path

from isaaclab.app import AppLauncher

LOGS = Path(__file__).resolve().parent.parent.parent / "logs" / "stairs"

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--policy", type=Path, help="시험할 정책 파일")
parser.add_argument("--speed", type=float, default=0.6, help="걷는 속도 (m/s)")
parser.add_argument("--num_envs", type=int, default=2000, help="시험하는 Spot의 수")
parser.add_argument("--seed", type=int, default=7)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
if args.policy is None:
    args.policy = max(LOGS.glob("*/model_*.pt"), key=lambda p: p.stat().st_mtime)

simulation_app = AppLauncher(args).app

import importlib.metadata

import torch
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.envs.mdp import UniformVelocityCommand
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg
from rsl_rl.runners import OnPolicyRunner

from ppo_cfg import SpotStairsPPOCfg
from stairs_env_cfg import STEP_HEIGHT, SpotStairsEnvCfg

GOAL = 5.7         # 통과로 치는 거리 (m)
TIME_LIMIT = 18.0  # 시험 시간 (s)
WALKING, PASSED, FELL = 0, 1, 2


def exam_env_cfg() -> SpotStairsEnvCfg:
    """연습 환경에서 우연한 요소를 빼고 모두 같은 조건으로 만든다."""
    cfg = SpotStairsEnvCfg()
    cfg.scene.num_envs = args.num_envs
    cfg.seed = args.seed
    cfg.sim.device = args.device

    # 승급하지 않고, 밀지 않고, 멈춘 채 앞(+x)을 보고 시작한다
    for name in list(vars(cfg.curriculum)):
        setattr(cfg.curriculum, name, None)
    cfg.events.push_robot = None
    cfg.events.reset_base.params["pose_range"] = {"x": (-0.5, 0.5), "y": (-0.5, 0.5)}
    cfg.events.reset_base.params["velocity_range"] = {}

    # 모두 같은 속도로 똑바로 걷는다. 도중에 명령이 바뀌지 않는다
    command = cfg.commands.base_velocity
    command.class_type = UniformVelocityCommand   # 느린 명령을 받는 Spot 없이 모두 같은 명령
    command.rel_standing_envs = 0.0
    command.rel_heading_envs = 1.0
    command.resampling_time_range = (1e6, 1e6)
    command.ranges.lin_vel_x = (args.speed, args.speed)
    command.ranges.lin_vel_y = (0.0, 0.0)
    command.ranges.heading = (0.0, 0.0)
    return cfg


def spread_robots(terrain):
    """Spot을 모든 줄(계단 높이)과 열(지형)에 고르게 나누어 세운다."""
    rows, cols = terrain.terrain_origins.shape[:2]
    robot = torch.arange(args.num_envs, device=terrain.device)
    terrain.terrain_levels[:] = robot % rows
    terrain.terrain_types[:] = (robot // rows) % cols
    terrain.env_origins[:] = terrain.terrain_origins[terrain.terrain_levels, terrain.terrain_types]


def load_policy(env):
    agent_cfg = handle_deprecated_rsl_rl_cfg(SpotStairsPPOCfg(), importlib.metadata.version("rsl-rl-lib"))
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=args.device)
    runner.load(str(args.policy))
    return runner.get_inference_policy(device=args.device)


def walk(env, policy) -> torch.Tensor:
    """끝까지 걷게 하고 Spot마다 결과(통과, 넘어짐, 못 감)를 돌려준다."""
    base = env.unwrapped
    base.reset()
    obs = env.get_observations()
    start_x = base.scene.terrain.env_origins[:, 0].clone()
    result = torch.full((args.num_envs,), WALKING, device=base.device)

    with torch.inference_mode():
        for _ in range(int(TIME_LIMIT / base.step_dt)):
            obs, _, done, _ = env.step(policy(obs))
            # 넘어진 Spot은 바로 처음 자리로 돌아가므로, 처음 나온 결과만 남긴다
            walking = result == WALKING
            distance = base.scene["robot"].data.root_pos_w[:, 0] - start_x
            result[walking & done.bool()] = FELL
            result[walking & ~done.bool() & (distance > GOAL)] = PASSED
    return result


def report(terrain, result):
    """계단 높이별 통과율을 표로 보여 준다."""
    start_z = terrain.terrain_origins[-1, :, 2][terrain.terrain_types]
    kinds = {"올라가기": start_z < -0.5, "내려가기": start_z > 0.5, "평지와 요철": start_z.abs() <= 0.5}
    rows = terrain.terrain_origins.shape[0]
    low, high = STEP_HEIGHT

    print(f"\n[시험] {args.policy}  속도 {args.speed} m/s", flush=True)
    for kind, mine in kinds.items():
        print(f"[시험] {kind}", flush=True)
        # 평지와 요철은 줄이 달라도 난이도가 비슷해 한 번에 센다
        groups = [("전체", mine)] if kind == "평지와 요철" else [
            (f"{100 * (low + (high - low) * (row + 0.5) / rows):4.1f} cm", mine & (terrain.terrain_levels == row))
            for row in range(rows)]
        for name, group in groups:
            passed, fell, stuck = (100 * (result[group] == r).float().mean().item() for r in (PASSED, FELL, WALKING))
            print(f"[시험]   {name}  {int(group.sum()):4d}마리  통과 {passed:3.0f}%  넘어짐 {fell:3.0f}%"
                  f"  못 감 {stuck:3.0f}%", flush=True)


def main():
    base = ManagerBasedRLEnv(cfg=exam_env_cfg())
    spread_robots(base.scene.terrain)
    env = RslRlVecEnvWrapper(base)
    result = walk(env, load_policy(env))
    report(base.scene.terrain, result)
    env.close()


main()
simulation_app.close()
