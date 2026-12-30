"""우리 맵의 계단에서 Spot을 시험한다. ROS 없이 계단만 본다.

사용법: ~/isaac-sim/python.sh isaac/scripts/climb_stairs.py [--headless] [--policy flat] [--tries 10]

시도마다 시작 위치(좌우 0.3 m)와 방향(15도)을 조금씩 바꾸고, 계단 위까지 똑바로 걷게 한다.
  통과: 계단 위에 도착해 2초 동안 서 있었다
  넘어짐: 몸통이 45도 넘게 기울었다
  못 감: 넘어지지는 않았지만 시간 안에 도착하지 못했다
"""

import argparse
import json
import math
from pathlib import Path

WORLDS = Path(__file__).resolve().parent.parent / "worlds"

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--policy", default="stairs", choices=["flat", "stairs"])
parser.add_argument("--tries", type=int, default=10, help="시험하는 횟수")
parser.add_argument("--headless", action="store_true")
args = parser.parse_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
from isaacsim.core.api import World
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot.policy.examples.robots import SpotFlatTerrainPolicy

from spot_stairs_policy import SpotStairsPolicy

PHYSICS_HZ = 500   # Spot 정책이 학습된 물리 주기
RENDER_HZ = 20
SPEED = 0.6         # 걷는 속도 (m/s)
TIME_LIMIT = 20     # 한 번 시험하는 시간 (s)
STAIRS = json.loads((WORLDS / "collapsed_building.json").read_text(encoding="utf-8"))["stairs"]
START_HEIGHT = 0.8   # 더 낮으면 펴진 다리가 바닥에 박혀 튕겨 오른다 (m)
BOTTOM, TOP = np.array(STAIRS["bottom"]), np.array(STAIRS["top"])   # 계단 앞과 계단 위


class Spot:
    """시뮬레이션 속의 Spot. command에 속도 명령을 넣으면 그대로 걷는다."""

    def __init__(self, world):
        policy = SpotStairsPolicy if args.policy == "stairs" else SpotFlatTerrainPolicy
        self.policy = policy(prim_path="/World/Spot", name="Spot", position=BOTTOM + [0, 0, START_HEIGHT])
        self.command = np.zeros(3)   # 앞(m/s), 왼쪽(m/s), 왼쪽으로 회전(rad/s)
        self.ready = False
        world.reset()
        world.add_physics_callback("spot", self.on_physics_step)

    def on_physics_step(self, step_size):
        if self.ready:
            self.policy.forward(step_size, self.command)
        else:
            self.policy.initialize()
            self.ready = True

    def restart(self, y_offset, yaw):
        """계단 앞에 기본자세로 다시 세운다. 발이 바닥에 닿기 직전 높이에서 놓는다."""
        robot = self.policy.robot
        robot.set_world_pose(BOTTOM + [0, y_offset, 0.55], euler_angles_to_quat(np.array([0, 0, yaw])))
        robot.set_joint_positions(np.array(self.policy.default_pos))
        robot.set_joint_velocities(np.zeros(12))
        robot.set_linear_velocity(np.zeros(3))
        robot.set_angular_velocity(np.zeros(3))
        self.policy._previous_action = np.zeros(12)
        self.command = np.zeros(3)

    def pose(self):
        """위치, 방향(rad), 기울기(도). 기울기는 몸통의 위쪽이 하늘에서 벗어난 각도다."""
        position, q = self.policy.robot.get_world_pose()
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        up = 1 - 2 * (q[1] ** 2 + q[2] ** 2)
        return position, yaw, float(np.degrees(np.arccos(np.clip(up, -1, 1))))


def climb_command(position, yaw):
    """계단 가운데 선을 따라 위로 걷는 명령. 1.5 m 앞의 가운데를 바라보게 방향을 고친다."""
    if position[0] >= TOP[0]:
        return np.zeros(3)
    error = math.atan2(TOP[1] - position[1], 1.5) - yaw
    error = math.atan2(math.sin(error), math.cos(error))
    return np.array([SPEED, 0.0, float(np.clip(1.5 * error, -0.8, 0.8))])


def advance(world):
    """0.05초를 진행한다. 화면이 없으면 그리지 않아서 더 빠르다."""
    if args.headless:
        for _ in range(PHYSICS_HZ // RENDER_HZ):
            world.step(render=False)
    else:
        world.step(render=True)


def climb(world, spot, y_offset, yaw):
    """한 번 올라가 보고 (결과, 걸린 시간, 마지막 위치)를 돌려준다."""
    spot.restart(y_offset, yaw)
    for _ in range(RENDER_HZ):   # 1초 동안 선다
        advance(world)

    arrived = None
    for step in range(TIME_LIMIT * RENDER_HZ):
        position, yaw, tilt = spot.pose()
        seconds = step / RENDER_HZ
        if tilt > 45:
            return "넘어짐", seconds, position
        if arrived is None and position[0] >= TOP[0] and position[2] > TOP[2] + 0.3:
            arrived = seconds
        if arrived is not None and seconds >= arrived + 2:
            return "통과", arrived, position
        spot.command = climb_command(position, yaw)
        advance(world)
    return "못 감", TIME_LIMIT, spot.pose()[0]


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1 / PHYSICS_HZ, rendering_dt=1 / RENDER_HZ)
    add_reference_to_stage(str(WORLDS / "collapsed_building.usda"), "/World/Environment")
    spot = Spot(world)
    set_camera_view(eye=[6.0, 2.2, 1.8], target=[10.5, 5.0, 1.0])
    advance(world)   # 첫 스텝에서 정책이 준비된다

    rng = np.random.default_rng(0)   # 정책이 달라도 같은 조건으로 시험한다
    results = []
    for number in range(1, args.tries + 1):
        y_offset, yaw = rng.uniform(-0.3, 0.3), math.radians(rng.uniform(-15, 15))
        result, seconds, position = climb(world, spot, y_offset, yaw)
        results.append(result)
        print(f"[계단] {number:2d}번: 시작 좌우 {y_offset:+.2f} m, 방향 {math.degrees(yaw):+.0f}도 -> {result} "
              f"({seconds:.1f}초, 마지막 위치 {np.round(position, 2)})", flush=True)
    print(f"[계단] {args.policy} 정책: {args.tries}번 중 통과 {results.count('통과')}, "
          f"넘어짐 {results.count('넘어짐')}, 못 감 {results.count('못 감')}", flush=True)


main()
simulation_app.close()
