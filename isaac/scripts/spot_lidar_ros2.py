"""Spot + 3D LiDAR + ROS 2 (Isaac Sim 4.5.0).

실행은 같은 폴더의 run_spot_lidar.sh 로 합니다.

발행: /points (PointCloud2, lidar_link), /imu (Imu, base_link), /ground_truth/odom, /tf, /clock
구독: /cmd_vel (Twist: linear.x, linear.y, angular.z), /hazard/stop (Bool: true인 동안 정지)
TF  : odom -> base_link -> lidar_link

--env collapsed 는 무너진 2층 건물이다. --demo를 붙이면 1층 경로를 따라 걷는다.

LiDAR 회전 속도(20Hz)와 렌더링 속도(20Hz)를 일부러 맞췄습니다. 4.5.0은 LiDAR가
렌더링보다 느리게 돌면 이전 프레임의 점이 버퍼에 남아 지도가 번질 수 있습니다.
"""

import argparse
import json
import math
from pathlib import Path

WORLDS = Path(__file__).resolve().parent.parent / "worlds"

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--env", default="warehouse", choices=["warehouse", "full_warehouse", "grid", "collapsed"])
parser.add_argument("--env-usd", help="직접 만든 맵 USD 경로 (--env 대신 사용)")
parser.add_argument("--spawn", type=float, nargs=3, metavar=("X", "Y", "Z"), help="시작 위치 (기본 0 0 0.8)")
parser.add_argument("--start", choices=["entrance", "floor2"], help="collapsed 맵의 시작 위치")
parser.add_argument("--lidar", default="OS1_REV6_32ch20hz1024res", help="LiDAR 설정 이름 (20Hz 권장)")
parser.add_argument("--lidar-height", type=float, default=0.20, help="몸통 중심에서 LiDAR까지 높이 [m]")
parser.add_argument("--demo", nargs="?", const="auto", choices=["auto", "square", "floor1", "floor2", "upstairs", "downstairs", "victims"],
                    help="/cmd_vel 대신 자동 보행 (upstairs는 입구에서 2층까지, downstairs는 2층에서 입구까지, victims는 더미 넷을 지나 2층까지. 셋 다 --policy stairs 필요)")
parser.add_argument("--policy", default="flat", choices=["flat", "stairs"], help="걷는 정책 (stairs는 우리가 학습한 계단 정책)")
parser.add_argument("--follow-cam", action="store_true", help="화면이 Spot을 뒤에서 따라감")
parser.add_argument("--no-gt-tf", action="store_true", help="정답 odom->base_link TF를 끔 (SLAM이 발행할 때)")
parser.add_argument("--no-dust", action="store_true", help="collapsed 맵의 먼지(안개) 효과를 끔")
parser.add_argument("--headless", action="store_true")
args, _ = parser.parse_known_args()
CLIMBING = ("upstairs", "downstairs", "victims")   # 계단을 지나는 경로
FROM_FLOOR2 = ("floor2", "downstairs")   # 2층에서 시작하는 경로

building = None
if args.env == "collapsed" and not args.env_usd:
    if not (WORLDS / "collapsed_building.usda").is_file():
        parser.error(f"맵 파일이 없습니다: {WORLDS / 'collapsed_building.usda'}")
    args.env_usd = str(WORLDS / "collapsed_building.usda")
    building = json.loads((WORLDS / "collapsed_building.json").read_text(encoding="utf-8"))
elif args.start or args.demo in ("floor1", "floor2", *CLIMBING):
    parser.error("--start와 --demo floor1/floor2/upstairs/downstairs/victims는 --env collapsed에서만 쓸 수 있습니다.")
if args.demo == "auto":
    args.demo = "square" if building is None else ("floor2" if args.start == "floor2" else "floor1")
if building and not args.start:
    args.start = "floor2" if args.demo in FROM_FLOOR2 else "entrance"
if building and args.demo in building["routes"] and (args.demo in FROM_FLOOR2) != (args.start == "floor2"):
    parser.error(f"--demo {args.demo}는 --start {args.start}에서 시작할 수 없습니다.")
if args.spawn is None:
    args.spawn = building["starts"][args.start] if building else [0.0, 0.0, 0.8]
if args.demo in CLIMBING and args.policy != "stairs":
    parser.error(f"--demo {args.demo}는 --policy stairs와 함께 쓰세요. 평지 정책은 계단을 지나지 못합니다.")
route = building["routes"].get(args.demo, []) if building else []

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import sys

import carb
import numpy as np
import omni.graph.core as og
import omni.kit.commands
import usdrt.Sdf
from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension, get_extension_path_from_name
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot.policy.examples.robots import SpotFlatTerrainPolicy
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

from spot_stairs_policy import SpotStairsPolicy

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
TURN_ERROR = 0.6  # 방향이 이보다 많이 틀어졌으면 멈춰서 제자리에서 돈다 (rad, 약 34도). 작게 하면 내려가는 계단 끝에서 멈칫거린다
TURN_SPEED = 0.8  # 제자리에서 도는 속도. 명령을 줄이면 계단 정책은 훨씬 더 느리게 돌아 좁은 곳에서 멈춘다 (rad/s)
HOLD_SPEED = 0.3  # 도는 동안 밀려난 자리에서 되돌아오는 최고 속도 (m/s)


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


def add_imu(body_path):
    """몸통 한가운데의 관성 센서(IMU). 가속도, 회전 속도, 몸의 기울기를 잰다. 잡음은 넣지 않았다."""
    # 발이 닿는 순간의 충격만 골라 읽지 않도록, 가속도는 한 프레임(0.05초) 동안 평균한다
    _, sensor = omni.kit.commands.execute("IsaacSensorCreateImuSensor", path="/imu", parent=body_path,
                                          linear_acceleration_filter_size=PHYSICS_HZ // RENDER_HZ)
    if sensor is None:
        fail("IMU를 만들지 못했습니다.")
    return str(sensor.GetPath())


def add_headlight(stage, body_path):
    """어두운 건물에서 앞을 비추는 조명. 몸통에 붙어 함께 움직인다."""
    light = UsdLux.SphereLight.Define(stage, f"{body_path}/headlight")
    light.CreateRadiusAttr(0.03)
    light.CreateIntensityAttr(2.0e7)
    light.CreateColorAttr(Gf.Vec3f(1.0, 0.96, 0.9))
    # 원뿔 모양으로만 비춘다.
    cone = UsdLux.ShapingAPI.Apply(light.GetPrim())
    cone.CreateShapingConeAngleAttr(35)
    cone.CreateShapingConeSoftnessAttr(0.5)
    # 조명은 원래 아래(-z)를 비춘다. y축으로 -85도 돌리면 앞쪽에서 5도 아래를 비춘다.
    xform = UsdGeom.XformCommonAPI(light)
    xform.SetTranslate(Gf.Vec3d(0.5, 0, 0.05))
    xform.SetRotate(Gf.Vec3f(0, -85, 0))


def add_dust():
    """먼지로 뿌연 공기. 렌더러의 안개 효과라서 화면에만 보이고 LiDAR 점에는 영향이 없다."""
    settings = carb.settings.get_settings()
    fog = "/rtx/fog/"
    settings.set(fog + "enabled", True)
    settings.set(fog + "fogDistanceBased/enabled", True)  # 멀수록 뿌옇게
    settings.set(fog + "fogColor", [0.45, 0.42, 0.37])
    settings.set(fog + "fogColorIntensity", 20.0)  # 먼지의 밝기
    settings.set(fog + "fogStartDist", 0.0)
    settings.set(fog + "fogEndDist", 15.0)  # 이 거리에서 가장 짙다 [m]
    settings.set(fog + "fogDistanceDensity", 0.3)  # 짙은 정도 (0~1)
    settings.set(fog + "fogHeightDensity", 0.0)  # 높이에 따른 안개는 쓰지 않는다


def build_ros_graph(body_path, lidar_path, imu_path):
    keys = og.Controller.Keys
    ros = "isaacsim.ros2.bridge."
    core = "isaacsim.core.nodes."

    nodes = [
        ("Tick", "omni.graph.action.OnPlaybackTick"),
        ("SimTime", core + "IsaacReadSimulationTime"),
        ("Context", ros + "ROS2Context"),
        ("Clock", ros + "ROS2PublishClock"),
        ("Twist", ros + "ROS2SubscribeTwist"),
        ("Stop", ros + "ROS2Subscriber"),
        ("Odom", core + "IsaacComputeOdometry"),
        ("PubOdom", ros + "ROS2PublishOdometry"),
        ("TfLidar", ros + "ROS2PublishRawTransformTree"),
        ("ReadImu", "isaacsim.sensors.physics.IsaacReadIMU"),
        ("PubImu", ros + "ROS2PublishImu"),
        ("RunOnce", core + "OgnIsaacRunOneSimulationFrame"),
        ("RenderProduct", core + "IsaacCreateRenderProduct"),
        ("Lidar", ros + "ROS2RtxLidarHelper"),
    ]
    connect = [
        ("Tick.outputs:tick", "Clock.inputs:execIn"),
        ("Tick.outputs:tick", "Twist.inputs:execIn"),
        ("Tick.outputs:tick", "Stop.inputs:execIn"),
        ("Tick.outputs:tick", "Odom.inputs:execIn"),
        ("Odom.outputs:execOut", "PubOdom.inputs:execIn"),
        ("Tick.outputs:tick", "TfLidar.inputs:execIn"),
        ("Tick.outputs:tick", "ReadImu.inputs:execIn"),
        ("ReadImu.outputs:execOut", "PubImu.inputs:execIn"),
        ("ReadImu.outputs:orientation", "PubImu.inputs:orientation"),
        ("ReadImu.outputs:angVel", "PubImu.inputs:angularVelocity"),
        ("ReadImu.outputs:linAcc", "PubImu.inputs:linearAcceleration"),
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
        ("Stop.inputs:messagePackage", "std_msgs"),
        ("Stop.inputs:messageName", "Bool"),
        ("Stop.inputs:topicName", "hazard/stop"),
        ("Odom.inputs:chassisPrim", [usdrt.Sdf.Path(body_path)]),
        ("PubOdom.inputs:topicName", "ground_truth/odom"),
        ("PubOdom.inputs:odomFrameId", "odom"),
        ("PubOdom.inputs:chassisFrameId", "base_link"),
        ("TfLidar.inputs:parentFrameId", "base_link"),
        ("TfLidar.inputs:childFrameId", "lidar_link"),
        ("TfLidar.inputs:translation", [0.0, 0.0, args.lidar_height]),
        ("ReadImu.inputs:imuPrim", [usdrt.Sdf.Path(imu_path)]),
        ("ReadImu.inputs:readGravity", True),  # 실제 IMU처럼 가만히 있어도 위쪽으로 9.81 m/s^2가 나온다
        ("PubImu.inputs:topicName", "imu"),
        ("PubImu.inputs:frameId", "base_link"),
        ("RenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(lidar_path)]),
        ("RenderProduct.inputs:width", 1),
        ("RenderProduct.inputs:height", 1),
        ("Lidar.inputs:type", "point_cloud"),
        ("Lidar.inputs:topicName", "points"),
        ("Lidar.inputs:frameId", "lidar_link"),
        # 한 프레임이 곧 한 바퀴이므로 fullScan 버퍼(번짐의 원인)를 쓰지 않는다.
        ("Lidar.inputs:fullScan", False),
    ]
    stamped = ["Clock", "PubOdom", "TfLidar", "PubImu"]
    with_context = ["Clock", "Twist", "Stop", "PubOdom", "TfLidar", "PubImu", "Lidar"]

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


def read_stop():
    """경보 노드의 정지 신호. 신호를 받은 적이 없으면 False."""
    node = og.Controller.node(f"{GRAPH_PATH}/Stop")
    # 출력 칸은 노드가 메시지 타입(Bool)을 읽은 뒤에 생긴다.
    if not node.get_attribute_exists("outputs:data"):
        return False
    return bool(og.Controller.get(node.get_attribute("outputs:data")))


def demo_command(t):
    """5초 직진 + 90도 회전을 반복한다."""
    turn_time = (np.pi / 2) / 0.6
    phase = t % (5.0 + turn_time)
    return np.array([0.6, 0.0, 0.0]) if phase < 5.0 else np.array([0.0, 0.0, 0.6])


def yaw_of(q):
    """쿼터니언(w, x, y, z)에서 yaw를 구한다."""
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


def route_command(position, yaw, index):
    """시뮬레이터의 정답 위치로 다음 경유점을 향해 걷는다. (명령, 다음 경유점 번호)를 돌려준다."""
    while index < len(route) and math.hypot(route[index][0] - position[0], route[index][1] - position[1]) < 0.3:
        index += 1
    if index == len(route):
        return np.zeros(3), index
    heading = math.atan2(route[index][1] - position[1], route[index][0] - position[0])
    error = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
    forward = 0.6 if abs(error) < TURN_ERROR else 0.0
    return np.array([forward, 0.0, float(np.clip(1.5 * error, -0.8, 0.8))]), index


def to_body(x, y, yaw):
    """맵 기준 속도를 몸 기준 (앞, 왼쪽) 속도로 바꾼다."""
    return math.cos(yaw) * x + math.sin(yaw) * y, math.cos(yaw) * y - math.sin(yaw) * x


def line_command(position, yaw, index):
    """route_command()와 같지만, 앞뒤 경유점을 잇는 선 위에 몸을 유지한다. 계단 위처럼 좁은 곳을 지날 때 쓴다.

    먼저 제자리에서 선의 방향으로 돈 다음, 선 위의 0.6 m 앞을 향해 걷는다. 선에서 벗어난 만큼은 옆걸음으로 돌아온다.
    도는 동안에는 선에서 가장 가까운 자리를 지킨다. 그냥 돌면 몸이 옆으로 밀려 벽에 걸린다.
    """
    _, index = route_command(position, yaw, index)
    if index == len(route):
        return np.zeros(3), index
    here, end = np.array(position[:2]), np.array(route[index])
    start = np.array(route[index - 1] if index else args.spawn[:2])
    length = np.linalg.norm(end - start)
    along = (end - start) / length
    done = float((here - start) @ along)   # 선을 따라 온 거리
    aim = start + along * min(done + 0.6, length)
    error = math.atan2(along[1], along[0]) - yaw
    error = math.atan2(math.sin(error), math.cos(error))
    turn = np.clip(1.5 * error, -0.8, 0.8)
    if abs(error) > TURN_ERROR:
        x, y = start + along * np.clip(done, 0.0, length) - here   # 1 m 벗어나면 1 m/s로 돌아온다
        forward, side = to_body(x, y, yaw)
        return np.array([np.clip(forward, -HOLD_SPEED, HOLD_SPEED), np.clip(side, -HOLD_SPEED, HOLD_SPEED),
                         math.copysign(TURN_SPEED, error)]), index
    x, y = 0.6 * (aim - here) / max(np.linalg.norm(aim - here), 1e-6)
    forward, side = to_body(x, y, yaw)
    return np.array([max(forward, 0.0), np.clip(side, -0.3, 0.3), turn]), index   # 옆걸음은 0.3 m/s까지만 배웠다


if not enable_extension("isaacsim.ros2.bridge"):
    fail("ROS 2 브리지를 켜지 못했습니다. run_spot_lidar.sh 로 실행했는지 확인하세요.")
simulation_app.update()

world = World(stage_units_in_meters=1.0, physics_dt=1 / PHYSICS_HZ, rendering_dt=1 / RENDER_HZ)
assets = get_assets_root_path()
if assets is None:
    fail("Isaac Sim 에셋 서버에 연결하지 못했습니다. 인터넷 연결을 확인하세요.")

add_reference_to_stage(args.env_usd or assets + ENVS[args.env], "/World/Environment")
SpotPolicy = SpotStairsPolicy if args.policy == "stairs" else SpotFlatTerrainPolicy
spot = SpotPolicy(prim_path=SPOT_PATH, name="Spot", position=np.array(args.spawn))
simulation_app.update()

stage = get_current_stage()
body = find_body(stage)
if body is None:
    fail("Spot 몸통 링크를 찾지 못했습니다.")
lidar = add_lidar(stage, body)
imu = add_imu(body)
if building:
    add_headlight(stage, body)
    if not args.no_dust:
        add_dust()
build_ros_graph(body, lidar, imu)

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
route_index = 0
fallen = False
stopped = False
camera_yaw = None
while simulation_app.is_running():
    world.step(render=True)
    if world.is_stopped():
        reset_needed = True
        walk_time = 0.0
        route_index = 0
        continue
    if not world.is_playing() or first_step:
        continue

    position, q = spot.robot.get_world_pose()
    stop = read_stop()
    if stop != stopped:
        print("[rescue_spot] 정지 신호: 멈춰서 측정합니다." if stop else "[rescue_spot] 정지 해제: 다시 걷습니다.", flush=True)
    stopped = stop
    if not stopped:
        walk_time += 1 / RENDER_HZ
    if stopped or walk_time < 2.0:  # 정지 신호를 받았거나, 착지 후 자세가 안정될 때까지 정지
        command = np.zeros(3)
    else:
        if args.demo == "square":
            target = demo_command(walk_time - 2.0)
        elif args.demo:
            before = route_index
            follow = line_command if args.policy == "stairs" else route_command
            target, route_index = follow(position, yaw_of(q), route_index)
            if args.demo in CLIMBING and before < route_index:
                print(f"[rescue_spot] 경유점 {route_index}/{len(route)} 도착: {walk_time - 2.0:.1f}초, "
                      f"위치 {np.round(position, 2)}", flush=True)
            if route_index == len(route) and before < route_index:
                print(f"[rescue_spot] 경로 '{args.demo}' 완료", flush=True)
        else:
            target = read_cmd_vel()
        command = np.clip(target, CMD_MIN, CMD_MAX)

    # 몸통의 위쪽 축이 45도 넘게 기울면 넘어진 것으로 본다 (쿼터니언은 w, x, y, z).
    tilted = 1 - 2 * (q[1] ** 2 + q[2] ** 2) < 0.7
    if tilted and not fallen:
        print("[rescue_spot] Spot이 넘어졌습니다. Stop 후 Play를 누르면 다시 시작합니다.", flush=True)
    fallen = tilted

    if args.follow_cam:
        yaw = yaw_of(q)
        if camera_yaw is None:
            camera_yaw = yaw
        camera_yaw += 0.08 * math.atan2(math.sin(yaw - camera_yaw), math.cos(yaw - camera_yaw))
        behind = np.array([math.cos(camera_yaw), math.sin(camera_yaw), 0.0])
        set_camera_view(eye=position - 2.2 * behind + np.array([0, 0, 0.9]), target=position + 0.8 * behind)

simulation_app.close()
