"""걷다가 오른쪽으로 90도 꺾을 때 자리를 얼마나 쓰는지 잰다. ROS 없이 빈 평지에서 돌린다.

사용법: ~/isaac-sim/python.sh isaac/scripts/check_turn.py [--headless] [--policy flat|stairs]

0.6 m/s로 걷다가 명령을 바꾸고, 80도를 돌 때까지 잰다.
  앞으로: 꺾기 시작한 곳에서 원래 가던 방향으로 가장 멀리 나간 거리. 좁은 곳에서는 이것이 작아야 한다
"""

import argparse
import itertools
import math

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--policy", default="stairs", choices=["flat", "stairs"])
parser.add_argument("--forward", type=float, nargs="+", default=[-0.2, 0.0, 0.2, 0.3, 0.4, 0.6], help="앞으로 (m/s)")
parser.add_argument("--side", type=float, nargs="+", default=[0.0, -0.3], help="왼쪽으로 (m/s), 음수는 오른쪽")
parser.add_argument("--turn", type=float, nargs="+", default=[-0.8, -1.0], help="왼쪽으로 돌기 (rad/s), 음수는 오른쪽")
parser.add_argument("--headless", action="store_true")
args = parser.parse_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
from isaacsim.core.api import World
from isaacsim.robot.policy.examples.robots import SpotFlatTerrainPolicy

from spot_stairs_policy import SpotStairsPolicy

PHYSICS_HZ, RENDER_HZ = 500, 20
TIME_LIMIT = 6.0   # 이 시간 안에 다 돌지 못하면 그만둔다 (s)


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1 / PHYSICS_HZ, rendering_dt=1 / RENDER_HZ)
    world.scene.add_default_ground_plane()
    policy = (SpotStairsPolicy if args.policy == "stairs" else SpotFlatTerrainPolicy)(
        prim_path="/World/Spot", name="Spot", position=np.array([0.0, 0.0, 0.8]))
    world.reset()
    command, ready = np.zeros(3), [False]

    def on_step(dt):
        if ready[0]:
            policy.forward(dt, command)
        else:
            policy.initialize()
            ready[0] = True

    world.add_physics_callback("turn", on_step)

    def walk(seconds, wanted):
        """명령대로 걸으며 0.05초마다 (x, y, 방향, 기울기)를 낸다."""
        command[:] = wanted
        for _ in range(int(seconds * RENDER_HZ)):
            for _ in range(1 if not args.headless else PHYSICS_HZ // RENDER_HZ):
                world.step(render=not args.headless)
            p, q = policy.robot.get_world_pose()
            yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
            yield p[0], p[1], math.degrees(yaw), math.degrees(math.acos(np.clip(1 - 2 * (q[1] ** 2 + q[2] ** 2), -1, 1)))

    list(walk(0.05, np.zeros(3)))
    for forward, side, turn in itertools.product(args.forward, args.side, args.turn):
        robot = policy.robot
        robot.set_world_pose(np.array([0.0, 0.0, 0.55]), np.array([1.0, 0.0, 0.0, 0.0]))
        robot.set_joint_positions(np.array(policy.default_pos))
        for reset, size in ((robot.set_joint_velocities, 12), (robot.set_linear_velocity, 3), (robot.set_angular_velocity, 3)):
            reset(np.zeros(size))
        policy._previous_action = np.zeros(12)
        list(walk(1.0, np.zeros(3)))
        x0, y0, yaw0, _ = list(walk(2.0, np.array([0.6, 0.0, 0.0])))[-1]

        path, result = [], "못 돎"
        for x, y, yaw, tilt in walk(TIME_LIMIT, np.array([forward, side, turn])):
            turned = (yaw0 - yaw + 180) % 360 - 180
            path.append((x - x0, y - y0, turned))
            if tilt > 45 or turned > 80:
                result = "넘어짐" if tilt > 45 else "돎"
                break
        path = np.array(path)
        print(f"[꺾기] 앞 {forward:+.1f} 옆 {side:+.1f} 돌기 {turn:+.1f} -> {result} {len(path) / RENDER_HZ:.1f}초, {path[-1, 2]:3.0f}도, "
              f"앞으로 {max(0, path[:, 0].max()):.2f} m, 오른쪽으로 {-path[-1, 1]:.2f} m", flush=True)


main()
simulation_app.close()
