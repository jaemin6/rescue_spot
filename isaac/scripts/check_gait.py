"""Spot이 걷는 모습을 잰다. 도착했는지가 아니라 어떻게 걷는지를 본다. ROS 없이 돌린다.

사용법: ~/isaac-sim/python.sh isaac/scripts/check_gait.py [--headless] [--policy flat|stairs] [--where flat|stairs] [--photos 폴더]

  무릎: 0도면 다리를 완전히 편 것이다. 기본자세는 약 -86도
  공중: 네 발이 모두 떨어져 있는 시간. 걷거나 빠르게 걸을 때(trot)는 0에 가깝다
  짝: 대각선 두 발(왼앞-오른뒤, 오른앞-왼뒤)이 함께 닿거나 함께 떨어져 있는 시간
"""

import argparse
import json
import math
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--policy", default="stairs", choices=["flat", "stairs"])
parser.add_argument("--where", default="flat", choices=["flat", "stairs"], help="flat은 빈 평지, stairs는 우리 맵의 계단")
parser.add_argument("--speed", type=float, default=0.6, help="걷는 속도 (m/s)")
parser.add_argument("--photos", type=Path, help="걷는 모습을 옆에서 찍어 저장할 폴더")
parser.add_argument("--headless", action="store_true")
args = parser.parse_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
import omni.replicator.core as rep
from isaacsim.core.api import World
from isaacsim.core.prims import RigidPrim
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
from isaacsim.robot.policy.examples.robots import SpotFlatTerrainPolicy
from PIL import Image
from pxr import UsdLux

from spot_stairs_policy import SpotStairsPolicy

WORLDS = Path(__file__).resolve().parent.parent / "worlds"
PHYSICS_HZ, RENDER_HZ = 500, 20
FEET = ["fl", "fr", "hl", "hr"]
PHOTO_TIME = (5.0, 6.6)   # 사진을 찍는 구간 (s). 그리는 것이 느려서 이때만 그린다
CONTACT = 1.0   # 이보다 큰 힘이 걸리면 발이 닿은 것으로 본다 (N)


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1 / PHYSICS_HZ, rendering_dt=1 / RENDER_HZ)
    start, goal_y, seconds = np.array([0.0, 0.0, 0.8]), 0.0, 8.0
    if args.where == "stairs":
        add_reference_to_stage(str(WORLDS / "collapsed_building.usda"), "/World/Environment")
        start = np.array(json.loads((WORLDS / "collapsed_building.json").read_text(encoding="utf-8"))["stairs"]["bottom"]) + [0, 0, 0.8]
        goal_y, seconds = start[1], 11.0
    else:
        world.scene.add_default_ground_plane()
    UsdLux.DomeLight.Define(get_current_stage(), "/World/GaitLight").CreateIntensityAttr(1200)

    policy = (SpotStairsPolicy if args.policy == "stairs" else SpotFlatTerrainPolicy)(prim_path="/World/Spot", name="Spot", position=start)
    feet = RigidPrim("/World/Spot/.*_foot", name="feet", track_contact_forces=True)
    world.reset()
    feet.initialize()
    assert [p.split("/")[-1][:2] for p in feet.prim_paths] == FEET, feet.prim_paths
    command, rows, ready = np.zeros(3), [], [False]

    def on_step(dt):
        if not ready[0]:
            policy.initialize()
            ready[0] = True
            return
        policy.forward(dt, command)
        position, q = policy.robot.get_world_pose()
        force = np.linalg.norm(feet.get_net_contact_forces(dt=dt), axis=1)
        rows.append(np.r_[position, q, policy.robot.get_joint_positions(), policy.robot.get_joint_velocities(),
                          policy.robot.get_measured_joint_efforts(), feet.get_world_poses()[0][:, 2], force])

    world.add_physics_callback("gait", on_step)
    photo = None
    if args.photos:
        args.photos.mkdir(parents=True, exist_ok=True)
        camera = rep.create.camera(position=(0, -2, 0.5), look_at=(0, 0, 0.4))
        photo = rep.AnnotatorRegistry.get_annotator("rgb")
        photo.attach([rep.create.render_product(camera, (480, 320))])

    for tick in range(int((2 + seconds) * RENDER_HZ)):
        if ready[0] and tick >= 2 * RENDER_HZ:   # 2초 서 있다가 걷는다
            position, q = policy.robot.get_world_pose()
            yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
            command[:] = [args.speed, 0.0, np.clip(1.5 * (math.atan2(goal_y - position[1], 1.5) - yaw), -0.8, 0.8)]
        shooting = photo is not None and PHOTO_TIME[0] <= tick / RENDER_HZ < PHOTO_TIME[1]
        if shooting:
            # 계단은 옆이 벽이라 비스듬히 뒤에서, 평지는 바로 옆에서 찍는다
            back, side = (1.5, 0.6) if args.where == "stairs" else (0.0, 1.8)
            x, y, z = policy.robot.get_world_pose()[0]
            with camera:
                rep.modify.pose(position=(float(x) - back, float(y) - side, float(z) + 0.2), look_at=(float(x), float(y), float(z) - 0.15))
        world.step(render=shooting or not args.headless)
        if args.headless and not shooting:
            for _ in range(PHYSICS_HZ // RENDER_HZ - 1):
                world.step(render=False)
        if shooting and len(photo.get_data()):
            Image.fromarray(photo.get_data()[:, :, :3]).save(args.photos / f"{tick:04d}.png")

    report(np.array(rows), list(policy.robot.dof_names))


def report(rows, names):
    data = rows[4 * PHYSICS_HZ:]   # 걷기 시작하고 2초 뒤부터
    position, joints, speed, torque = data[:, :3], data[:, 7:19], data[:, 19:31], data[:, 31:43]
    down = data[:, 47:51] > CONTACT
    knee = [i for i, n in enumerate(names) if n.endswith("kn")]
    hips = [i for i in range(12) if i not in knee]
    time = len(data) / PHYSICS_HZ
    up = data[:, 2] - np.convolve(np.pad(data[:, 2], 250, mode="edge"), np.ones(501) / 501, "valid")
    steps = [int((down[1:, f] & ~down[:-1, f]).sum()) for f in range(4)]
    tag = f"[걸음새] {args.policy} 정책, {'계단' if args.where == 'stairs' else '평지'}"
    print(f"{tag}: {time:.0f}초 동안 {np.linalg.norm(np.diff(position[::50], axis=0), axis=1).sum() / time:.2f} m/s (명령 {args.speed})")
    print(f"{tag}: 무릎 평균 {np.degrees(joints[:, knee].mean()):.0f}도, 범위 {np.degrees(np.percentile(joints[:, knee], 2)):.0f}~{np.degrees(np.percentile(joints[:, knee], 98)):.0f}도, 다리별 평균 {np.degrees(joints[:, knee].mean(axis=0)).round()}")
    print(f"{tag}: 몸 높이 {position[:, 2].mean():.2f} m(맵 기준), 위아래 흔들림 표준편차 {up.std() * 100:.1f} cm")
    print(f"{tag}: 발이 닿은 시간 {(down.mean(axis=0) * 100).round()}% ({FEET}), 네 발 모두 공중 {(~down).all(axis=1).mean() * 100:.0f}%, 네 발 모두 바닥 {down.all(axis=1).mean() * 100:.0f}%")
    print(f"{tag}: 짝 {((down[:, 0] == down[:, 3]).mean() + (down[:, 1] == down[:, 2]).mean()) * 50:.0f}%, 1초에 발 딛기 {[round(s / time, 1) for s in steps]}")
    print(f"{tag}: 최대 토크 엉덩이 {np.abs(torque[:, hips]).max():.0f}, 무릎 {np.abs(torque[:, knee]).max():.0f} Nm, 최대 속도 엉덩이 {np.abs(speed[:, hips]).max():.0f}, 무릎 {np.abs(speed[:, knee]).max():.0f} rad/s", flush=True)


main()
simulation_app.close()
