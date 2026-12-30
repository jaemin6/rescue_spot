"""우리 맵의 계단에서 Spot을 시험한다. ROS 없이 계단만 본다.

사용법: ~/isaac-sim/python.sh isaac/scripts/climb_stairs.py [--headless] [--policy flat]
"""

import argparse
import json
from pathlib import Path

WORLDS = Path(__file__).resolve().parent.parent / "worlds"

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--policy", default="stairs", choices=["flat", "stairs"])
parser.add_argument("--headless", action="store_true")
args = parser.parse_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
from isaacsim.core.api import World
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot.policy.examples.robots import SpotFlatTerrainPolicy

from spot_stairs_policy import SpotStairsPolicy

PHYSICS_HZ = 500   # Spot 정책이 학습된 물리 주기
RENDER_HZ = 20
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

    def pose(self):
        """위치와 기울기(도). 기울기는 몸통의 위쪽이 하늘에서 벗어난 각도다."""
        position, q = self.policy.robot.get_world_pose()
        up = 1 - 2 * (q[1] ** 2 + q[2] ** 2)
        return position, float(np.degrees(np.arccos(np.clip(up, -1, 1))))


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1 / PHYSICS_HZ, rendering_dt=1 / RENDER_HZ)
    add_reference_to_stage(str(WORLDS / "collapsed_building.usda"), "/World/Environment")
    spot = Spot(world)
    set_camera_view(eye=[6.0, 2.2, 1.8], target=[10.5, 5.0, 1.0])

    # 1조각: 계단 앞에 3초 동안 서 있는다
    for _ in range(3 * RENDER_HZ):
        world.step(render=True)
    position, tilt = spot.pose()
    print(f"[계단] 서 있음: 위치 {np.round(position, 2)}, 기울기 {tilt:.0f}도", flush=True)
    if args.policy == "stairs":
        middle = spot.policy.height_scan().reshape(11, 17)[5]
        print(f"[계단] 보이는 높이(뒤->앞): {np.round(middle, 2)}", flush=True)


main()
simulation_app.close()
