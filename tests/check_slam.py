"""SLAM이 구한 위치와 지도를 시뮬레이터의 정답과 비교해 채점한다. 2D와 3D에 똑같이 쓴다.

사용법: SLAM을 켠 뒤 다른 터미널에서 실행하고, 그다음 녹화를 재생한다.
    source /opt/ros/humble/setup.bash
    python3 ~/rescue_spot/tests/check_slam.py
재생이 끝나면(5초 동안 새 위치가 없으면) 점수를 출력하고 끝난다.
2층에서 시작한 녹화라면 --start floor2를 붙인다.

지도까지 채점하려면 정답 점이 필요하다. 처음 한 번만 만든다.
    ~/isaac-sim/python.sh ~/rescue_spot/isaac/scripts/export_map_surface.py
"""

import argparse
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parent.parent
SURFACE = ROOT / "data/truth/collapsed_building.npy"
SLICE = (0.3, 0.9)   # 2D 지도가 담는 높이 (바닥 기준, m). config/slam_2d.yaml과 같다
SPAWN_HEIGHT = 0.8   # Spot은 바닥보다 이만큼 위에서 시작한다 (m)
CELL = 0.05          # 지도 한 칸의 크기 (m)
WAIT = 5.0   # 이만큼 새 위치가 없으면 끝난 것으로 본다 (초)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def row(stamp, position, q):
    """시각, 위치 3개, 자세(쿼터니언) 4개를 한 줄로 만든다."""
    return (seconds(stamp), position.x, position.y, position.z, q.x, q.y, q.z, q.w)


class Recorder(Node):
    """채점에 필요한 것을 모은다. SLAM에는 아무것도 보내지 않는다."""

    def __init__(self):
        super().__init__("check_slam")
        self.truth = []      # 정답 위치
        self.odom = []       # LiDAR 위치 추정 (odom -> base_link)
        self.fix = []        # SLAM이 고친 양 (map -> odom)
        self.grid = None     # 마지막 2D 지도
        self.cloud = None    # 마지막 3D 지도
        self.last = None     # 마지막으로 위치를 받은 때

        self.create_subscription(Odometry, "/ground_truth/odom", self.on_truth, 100)
        self.create_subscription(Odometry, "/lidar/odom", self.on_odom, 100)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 200)
        # 지도는 늦게 켜도 마지막 것을 받을 수 있게 한다
        keep = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_grid, keep)
        self.create_subscription(PointCloud2, "/cloud_map", self.on_cloud, keep)

    def on_truth(self, msg):
        self.truth.append(row(msg.header.stamp, msg.pose.pose.position, msg.pose.pose.orientation))

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        if q.x == q.y == q.z == q.w == 0.0:   # 위치를 놓친 순간
            return
        self.odom.append(row(msg.header.stamp, msg.pose.pose.position, q))
        self.last = time.monotonic()

    def on_tf(self, msg):
        for tf in msg.transforms:
            if tf.header.frame_id == "map" and tf.child_frame_id == "odom":
                self.fix.append(row(tf.header.stamp, tf.transform.translation, tf.transform.rotation))

    def on_grid(self, msg):
        self.grid = msg

    def on_cloud(self, msg):
        self.cloud = msg


def combine(first, second):
    """좌표 변환 두 개를 잇는다. (위치, 자세)를 돌려준다."""
    a, b = Rotation.from_quat(first[:, 4:]), Rotation.from_quat(second[:, 4:])
    return first[:, 1:4] + a.apply(second[:, 1:4]), a * b


def match_start(truth, position, rotation):
    """출발할 때의 위치와 방향을 정답에 맞추는 함수를 만든다. 지도 좌표를 정답 좌표로 옮긴다."""
    align = Rotation.from_quat(truth[0, 4:]) * rotation[0].inv()
    return align, lambda points: align.apply(points - position[0]) + truth[0, 1:4]


def position_errors(truth, position, rotation):
    """출발할 때의 위치와 방향만 맞춘 뒤, 정답과의 거리 (평면, 3D)와 방향 차이[도]를 구한다."""
    true_rotation = Rotation.from_quat(truth[:, 4:])
    align, to_truth = match_start(truth, position, rotation)
    gap = to_truth(position) - truth[:, 1:4]
    turn = np.degrees((align * rotation * true_rotation.inv()).magnitude())
    return np.hypot(gap[:, 0], gap[:, 1]), np.linalg.norm(gap, axis=1), turn


def print_by_floor(truth, position, rotation, start):
    """계단을 오른 녹화라면 1층, 계단, 2층으로 나누어 오차를 보여 준다. 높이 차이는 +면 추정이 더 높다."""
    height = truth[:, 3] + start[2]   # 바닥에서 몸통까지. 1층에 서면 약 0.5, 2층에 서면 약 3.3 (m)
    if np.ptp(height[len(height) // 10:]) < 1.0:
        return
    _, to_truth = match_start(truth, position, rotation)
    gap = to_truth(position) - truth[:, 1:4]
    full = np.linalg.norm(gap, axis=1)
    print(f"{'  나누어 보면 (cm)':<18}{'평균':>6}{'최대':>6}   높이 차이 평균")
    for name, part in (("1층", height < 0.65), ("계단", (height >= 0.65) & (height <= 3.15)), ("2층", height > 3.15)):
        if part.any():
            print(f"    {name:<14}{full[part].mean() * 100:8.1f}{full[part].max() * 100:8.1f}{gap[part, 2].mean() * 100:+10.1f}")


def check_position(node, start):
    """위치를 채점하고, 지도 좌표를 정답 좌표로 옮기는 함수를 돌려준다."""
    truth, odom = np.array(node.truth), np.array(node.odom)
    fix = np.array(sorted(node.fix)) if node.fix else None

    # SLAM이 시작된 뒤의 위치만 쓴다
    if fix is not None:
        odom = odom[odom[:, 0] >= fix[0, 0]]
    if len(odom) < 2 or len(truth) < 2:
        raise SystemExit("위치를 받지 못했습니다. SLAM과 녹화 재생을 확인하세요.")

    # 같은 시각의 정답과 짝짓는다
    order = np.abs(truth[:, 0][None] - odom[:, 0][:, None]).argmin(axis=1)
    truth = truth[order]
    walked = np.linalg.norm(np.diff(truth[:, 1:3], axis=0), axis=1).sum()
    print(f"걸은 거리 {walked:.1f} m, 비교한 위치 {len(odom)}개")
    print(f"{'위치 오차 (cm)':<16}{'평균':>6}{'최대':>6}{'끝':>6}   방향 평균(도)")

    methods = [("LiDAR 위치 추정", odom[:, 1:4], Rotation.from_quat(odom[:, 4:]))]
    if fix is None:
        print("map -> odom TF가 없어 LiDAR 위치 추정만 채점합니다.")
    else:
        # 그 순간까지 받은 가장 최근의 보정을 쓴다
        latest = np.clip(np.searchsorted(fix[:, 0], odom[:, 0], side="right") - 1, 0, None)
        methods.append(("SLAM", *combine(fix[latest], odom)))

    for name, position, rotation in methods:
        flat, full, turn = position_errors(truth, position, rotation)
        scores = [(f"{name} 평면", flat)]
        if name != "SLAM" or node.cloud is not None:   # 2D SLAM은 높이를 구하지 않는다
            scores.append((f"{name} 3D", full))
        for label, error in scores:
            print(f"{label:<16}{error.mean() * 100:8.1f}{error.max() * 100:8.1f}{error[-1] * 100:8.1f}   {turn.mean():.2f}")
        if name != "SLAM" or node.cloud is not None:
            print_by_floor(truth, position, rotation, start)
    return match_start(truth, *methods[-1][1:])[1]


def print_tilt(points, world):
    """1층 바닥이 지도에서 얼마나 기울었는지 잰다. 채점은 출발 자세를 정답에 맞추므로 기울기가 점수에 나타나지 않는다.

    points는 지도 좌표 그대로, world는 같은 점을 정답 좌표로 옮긴 것이다. world는 바닥의 점을 고르는 데만 쓴다.
    """
    floor = points[np.abs(world[:, 2]) < 0.1]
    if len(floor) < 100:
        return
    # 바닥 점들에 평면을 맞춘다. 가장 얇은 방향이 평면에 수직인 방향이다
    normal = np.linalg.svd(floor - floor.mean(axis=0), full_matrices=False)[2][2]
    tilt = np.degrees(np.arccos(min(abs(normal[2]), 1.0)))
    print(f"지도의 1층 바닥 기울기 {tilt:.1f}도 (10 m에 {1000 * np.tan(np.radians(tilt)):.0f} cm)")


def print_map_error(name, distance):
    near = [100 * (distance < limit).mean() for limit in (0.1, 0.2)]
    print(f"{name:<20}{np.median(distance) * 100:8.1f}{near[0]:9.0f}{near[1]:9.0f}   ({len(distance)}개)")


def check_map(node, to_truth, start):
    """지도의 점에서 가장 가까운 실제 물체까지의 거리를 잰다."""
    if node.grid is None and node.cloud is None:
        print("지도를 받지 못해 위치만 채점했습니다.")
        return
    if not SURFACE.is_file():
        print(f"정답 점이 없어 위치만 채점했습니다. export_map_surface.py로 만드세요: {SURFACE}")
        return
    surface = np.load(SURFACE)
    low, high = surface[:, :2].min(axis=0), surface[:, :2].max(axis=0)
    inside = lambda p: ((p[:, :2] > low) & (p[:, :2] < high)).all(axis=1)
    floor = start[2] - SPAWN_HEIGHT   # Spot이 있는 층의 바닥 높이
    in_slice = lambda p: (p[:, 2] > floor + SLICE[0]) & (p[:, 2] < floor + SLICE[1])
    header = f"\n{'지도 오차':<18}{'중앙값(cm)':>6}{'10cm 안(%)':>8}{'20cm 안(%)':>8}"

    # rtabmap은 2D 지도도 함께 내보내므로, 3D 지도가 있으면 그것을 채점한다
    if node.cloud is not None:
        raw = read_points_numpy(node.cloud, ("x", "y", "z")).astype(float)
        points = to_truth(raw) + start
        print_tilt(raw, points)
        print(header)
        points = points[inside(points)]
        print_map_error("3D 지도 전체", cKDTree(surface).query(points, workers=-1)[0])
        # 2D 지도와 같은 높이만 잘라 같은 크기의 칸으로 만든다
        flat = np.unique(np.round(points[in_slice(points)][:, :2] / CELL), axis=0) * CELL
        name = "3D 지도 (2D 높이만)"
    else:
        print(header)
        info = node.grid.info
        grid = np.array(node.grid.data).reshape(info.height, info.width)
        gy, gx = np.nonzero(grid > 50)
        flat = np.c_[info.origin.position.x + (gx + 0.5) * info.resolution,
                     info.origin.position.y + (gy + 0.5) * info.resolution, np.zeros(len(gx))]
        flat = to_truth(flat) + start
        flat = flat[inside(flat)][:, :2]
        name = "2D 지도"
    print_map_error(name, cKDTree(surface[in_slice(surface)][:, :2]).query(flat, workers=-1)[0])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--start", default="entrance", choices=["entrance", "floor2"], help="녹화를 시작한 곳")
    parser.add_argument("--save-odom", type=Path, help="LiDAR가 추정한 위치를 저장할 파일 (.npy). bag_to_gif.py에 쓴다")
    args = parser.parse_args()
    starts = json.loads((ROOT / "isaac/worlds/collapsed_building.json").read_text(encoding="utf-8"))["starts"]

    rclpy.init()
    node = Recorder()
    print("녹화 재생을 기다립니다. (Ctrl+C로 멈추면 그때까지로 채점)", flush=True)
    try:
        while node.last is None or time.monotonic() - node.last < WAIT:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    start = np.array(starts[args.start][:3])
    to_truth = check_position(node, start)
    if args.save_odom:
        np.save(args.save_odom, np.array(node.odom))
    check_map(node, to_truth, start)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
