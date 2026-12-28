"""Spot + 3D LiDAR + ROS 2 (Isaac Sim 4.5.0).

실행은 같은 폴더의 run_spot_lidar.sh 로 합니다.

발행: /points (PointCloud2, lidar_link), /ground_truth/odom, /tf, /clock
구독: /cmd_vel (Twist: linear.x, linear.y, angular.z)
TF  : odom -> base_link -> lidar_link

LiDAR 회전 속도(20Hz)와 렌더링 속도(20Hz)를 일부러 맞췄습니다. 4.5.0은 LiDAR가
렌더링보다 느리게 돌면 이전 프레임의 점이 버퍼에 남아 지도가 번질 수 있습니다.
"""

import argparse

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--env", default="warehouse", choices=["warehouse", "full_warehouse", "grid"])
parser.add_argument("--env-usd", help="직접 만든 맵 USD 경로 (--env 대신 사용)")
parser.add_argument("--spawn", type=float, nargs=3, default=[0.0, 0.0, 0.8], metavar=("X", "Y", "Z"))
parser.add_argument("--lidar", default="OS1_REV6_32ch20hz1024res", help="LiDAR 설정 이름 (20Hz 권장)")
parser.add_argument("--lidar-height", type=float, default=0.20, help="몸통 중심에서 LiDAR까지 높이 [m]")
parser.add_argument("--demo", action="store_true", help="/cmd_vel 대신 사각형으로 자동 보행")
parser.add_argument("--no-gt-tf", action="store_true", help="정답 odom->base_link TF를 끔 (SLAM이 발행할 때)")
parser.add_argument("--headless", action="store_true")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import sys
from pathlib import Path

import numpy as np
import omni.graph.core as og
import omni.kit.commands
import usdrt.Sdf
from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension, get_extension_path_from_name
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
from isaacsim.robot.policy.examples.robots import SpotFlatTerrainPolicy
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, Usd, UsdGeom, UsdPhysics

PHYSICS_HZ = 500  # Spot 정책이 학습된 물리 주기
RENDER_HZ = 20  # LiDAR 회전 속도와 같아야 함
SPOT_PATH = "/World/Spot"
GRAPH_PATH = "/World/ROS2Graph"
ENVS = {
    "warehouse": "/Isaac/Environments/Simple_Warehouse/warehouse.usd",
    "full_warehouse": "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd",
    "grid": "/Isaac/Environments/Grid/default_environment.usd",
}
# 정책 학습 범위(-2~3, +-1.5, +-2)보다 좁게 제한
CMD_MIN = np.array([-1.0, -0.5, -1.0])
CMD_MAX = np.array([1.5, 0.5, 1.0])


def fail(message):
    print(f"[rescue_spot] 오류: {message}", flush=True)
    simulation_app.close()
    sys.exit(1)


def find_body(stage):
    """Spot의 몸통 링크(강체)를 찾는다."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(SPOT_PATH)):
        if prim.GetName() == "body" and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return str(prim.GetPath())
    return None


def add_lidar(stage, body_path):
    config_dir = Path(get_extension_path_from_name("isaacsim.sensors.rtx")) / "data" / "lidar_configs"
    if config_dir.is_dir() and not args.lidar.startswith("Example_") and not list(config_dir.rglob(f"{args.lidar}.json")):
        names = sorted(p.stem for p in config_dir.rglob("*.json"))
        fail(f"LiDAR 설정 '{args.lidar}'이 없습니다. 사용 가능: {names}")

    # 눈에 보이는 받침대. LiDAR 원점보다 아래에 두고 충돌체는 붙이지 않는다.
    mount = UsdGeom.Cylinder.Define(stage, f"{body_path}/lidar_mount")
    mount.CreateRadiusAttr(0.04)
    mount.CreateHeightAttr(0.06)
    mount.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.1, 0.1)])
    UsdGeom.XformCommonAPI(mount).SetTranslate(Gf.Vec3d(0, 0, args.lidar_height - 0.08))

    _, sensor = omni.kit.commands.execute(
        "IsaacSensorCreateRtxLidar",
        path="/lidar",
        parent=body_path,
        config=args.lidar,
        translation=(0, 0, args.lidar_height),
        orientation=Gf.Quatd(1.0, 0.0, 0.0, 0.0),
    )
    if sensor is None:
        fail("LiDAR를 만들지 못했습니다.")
    return str(sensor.GetPath())


def build_ros_graph(body_path, lidar_path):
    keys = og.Controller.Keys
    ros = "isaacsim.ros2.bridge."
    core = "isaacsim.core.nodes."

    nodes = [
        ("Tick", "omni.graph.action.OnPlaybackTick"),
        ("SimTime", core + "IsaacReadSimulationTime"),
        ("Context", ros + "ROS2Context"),
        ("Clock", ros + "ROS2PublishClock"),
        ("Twist", ros + "ROS2SubscribeTwist"),
        ("Odom", core + "IsaacComputeOdometry"),
        ("PubOdom", ros + "ROS2PublishOdometry"),
        ("TfLidar", ros + "ROS2PublishRawTransformTree"),
        ("RunOnce", core + "OgnIsaacRunOneSimulationFrame"),
        ("RenderProduct", core + "IsaacCreateRenderProduct"),
        ("Lidar", ros + "ROS2RtxLidarHelper"),
    ]
    connect = [
        ("Tick.outputs:tick", "Clock.inputs:execIn"),
        ("Tick.outputs:tick", "Twist.inputs:execIn"),
        ("Tick.outputs:tick", "Odom.inputs:execIn"),
        ("Odom.outputs:execOut", "PubOdom.inputs:execIn"),
        ("Tick.outputs:tick", "TfLidar.inputs:execIn"),
        ("Tick.outputs:tick", "RunOnce.inputs:execIn"),
        ("RunOnce.outputs:step", "RenderProduct.inputs:execIn"),
        ("RenderProduct.outputs:execOut", "Lidar.inputs:execIn"),
        ("RenderProduct.outputs:renderProductPath", "Lidar.inputs:renderProductPath"),
        ("Odom.outputs:position", "PubOdom.inputs:position"),
        ("Odom.outputs:orientation", "PubOdom.inputs:orientation"),
        ("Odom.outputs:linearVelocity", "PubOdom.inputs:linearVelocity"),
        ("Odom.outputs:angularVelocity", "PubOdom.inputs:angularVelocity"),
    ]
    values = [
        ("Twist.inputs:topicName", "cmd_vel"),
        ("Odom.inputs:chassisPrim", [usdrt.Sdf.Path(body_path)]),
        ("PubOdom.inputs:topicName", "ground_truth/odom"),
        ("PubOdom.inputs:odomFrameId", "odom"),
        ("PubOdom.inputs:chassisFrameId", "base_link"),
        ("TfLidar.inputs:parentFrameId", "base_link"),
        ("TfLidar.inputs:childFrameId", "lidar_link"),
        ("TfLidar.inputs:translation", [0.0, 0.0, args.lidar_height]),
        ("RenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(lidar_path)]),
        ("RenderProduct.inputs:width", 1),
        ("RenderProduct.inputs:height", 1),
        ("Lidar.inputs:type", "point_cloud"),
        ("Lidar.inputs:topicName", "points"),
        ("Lidar.inputs:frameId", "lidar_link"),
        # 한 프레임이 곧 한 바퀴이므로 fullScan 버퍼(번짐의 원인)를 쓰지 않는다.
        ("Lidar.inputs:fullScan", False),
    ]
    stamped = ["Clock", "PubOdom", "TfLidar"]
    with_context = ["Clock", "Twist", "PubOdom", "TfLidar", "Lidar"]

    if not args.no_gt_tf:
        nodes.append(("TfOdom", ros + "ROS2PublishRawTransformTree"))
        connect += [
            ("Odom.outputs:execOut", "TfOdom.inputs:execIn"),
            ("Odom.outputs:position", "TfOdom.inputs:translation"),
            ("Odom.outputs:orientation", "TfOdom.inputs:rotation"),
        ]
        values += [("TfOdom.inputs:parentFrameId", "odom"), ("TfOdom.inputs:childFrameId", "base_link")]
        stamped.append("TfOdom")
        with_context.append("TfOdom")

    connect += [("SimTime.outputs:simulationTime", f"{n}.inputs:timeStamp") for n in stamped]
    connect += [("Context.outputs:context", f"{n}.inputs:context") for n in with_context]

    og.Controller.edit(
        {"graph_path": GRAPH_PATH, "evaluator_name": "execution"},
        {keys.CREATE_NODES: nodes, keys.CONNECT: connect, keys.SET_VALUES: values},
    )


def read_cmd_vel():
    linear = og.Controller.get(og.Controller.attribute(f"{GRAPH_PATH}/Twist.outputs:linearVelocity"))
    angular = og.Controller.get(og.Controller.attribute(f"{GRAPH_PATH}/Twist.outputs:angularVelocity"))
    return np.array([linear[0], linear[1], angular[2]], dtype=float)


def demo_command(t):
    """5초 직진 + 90도 회전을 반복한다."""
    turn_time = (np.pi / 2) / 0.6
    phase = t % (5.0 + turn_time)
    return np.array([0.6, 0.0, 0.0]) if phase < 5.0 else np.array([0.0, 0.0, 0.6])


if not enable_extension("isaacsim.ros2.bridge"):
    fail("ROS 2 브리지를 켜지 못했습니다. run_spot_lidar.sh 로 실행했는지 확인하세요.")
simulation_app.update()

world = World(stage_units_in_meters=1.0, physics_dt=1 / PHYSICS_HZ, rendering_dt=1 / RENDER_HZ)
assets = get_assets_root_path()
if assets is None:
    fail("Isaac Sim 에셋 서버에 연결하지 못했습니다. 인터넷 연결을 확인하세요.")

add_reference_to_stage(args.env_usd or assets + ENVS[args.env], "/World/Environment")
spot = SpotFlatTerrainPolicy(prim_path=SPOT_PATH, name="Spot", position=np.array(args.spawn))
simulation_app.update()

stage = get_current_stage()
body = find_body(stage)
if body is None:
    fail("Spot 몸통 링크를 찾지 못했습니다.")
lidar = add_lidar(stage, body)
build_ros_graph(body, lidar)

command = np.zeros(3)
first_step = True
reset_needed = False


def on_physics_step(step_size):
    global first_step, reset_needed
    if first_step:
        spot.initialize()
        first_step = False
    elif reset_needed:
        world.reset(True)
        reset_needed = False
        first_step = True
    else:
        spot.forward(step_size, command)


world.reset()
world.add_physics_callback("spot_policy", callback_fn=on_physics_step)
print(f"[rescue_spot] 준비 완료: body={body}, lidar={lidar} ({args.lidar})", flush=True)

walk_time = 0.0
fallen = False
while simulation_app.is_running():
    world.step(render=True)
    if world.is_stopped():
        reset_needed = True
        walk_time = 0.0
        continue
    if not world.is_playing() or first_step:
        continue

    walk_time += 1 / RENDER_HZ
    if walk_time < 2.0:  # 착지 후 자세가 안정될 때까지 정지
        command = np.zeros(3)
    else:
        target = demo_command(walk_time - 2.0) if args.demo else read_cmd_vel()
        command = np.clip(target, CMD_MIN, CMD_MAX)

    # 몸통의 위쪽 축이 45도 넘게 기울면 넘어진 것으로 본다 (쿼터니언은 w, x, y, z).
    _, q = spot.robot.get_world_pose()
    tilted = 1 - 2 * (q[1] ** 2 + q[2] ** 2) < 0.7
    if tilted and not fallen:
        print("[rescue_spot] Spot이 넘어졌습니다. Stop 후 Play를 누르면 다시 시작합니다.", flush=True)
    fallen = tilted

simulation_app.close()
