"""IMU 값이 맞는지 시뮬레이터의 정답과 비교한다.

사용법: 먼저 이것을 켜고, 다른 터미널에서 시뮬레이터를 실행한다.
    source /opt/ros/humble/setup.bash
    python3 ~/rescue_spot/tests/check_imu.py
같은 시각을 달고 있어도 IMU는 정답보다 한 프레임(0.05초) 전의 값이다. LiDAR도 약 0.06초 전의 값이라 IMU와 LiDAR는
서로 맞는다. 그래서 IMU를 고치지 않고, 여기서는 한 프레임 전의 정답과 비교한다.

시뮬레이터가 끝나면(5초 동안 새 값이 없으면) 결과를 출력하고 끝난다.
"""

import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu

GRAVITY = 9.81
STILL = 0.02   # 정답 위치가 0.05초 동안 이보다 적게 움직이면 서 있는 것으로 본다 (m/s로는 0.4)
WAIT = 5.0
FRAME = 0.05   # 한 프레임 (초)


def seconds(stamp):
    return round(stamp.sec + stamp.nanosec * 1e-9, 3)


class Recorder(Node):
    def __init__(self):
        super().__init__("check_imu")
        self.imu, self.truth, self.last = {}, {}, None
        self.create_subscription(Imu, "/imu", self.on_imu, 100)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_truth, 100)

    def on_imu(self, msg):
        q, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        self.imu[seconds(msg.header.stamp)] = (q.x, q.y, q.z, q.w, w.x, w.y, w.z, a.x, a.y, a.z)
        self.last = time.monotonic()

    def on_truth(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.truth[seconds(msg.header.stamp)] = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def tilt_from_acceleration(a):
    """가속도만으로 구한 앞뒤, 좌우 기울기(도). 서 있을 때만 맞다. 실제 IMU도 이 원리로 수평을 안다."""
    return np.degrees([np.arctan2(a[1], a[2]), np.arctan2(-a[0], np.hypot(a[1], a[2]))])


def main():
    rclpy.init()
    node = Recorder()
    print("시뮬레이터를 기다립니다.", flush=True)
    try:
        while node.last is None or time.monotonic() - node.last < WAIT:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass

    before = lambda t: round(t - FRAME, 3)
    times = np.array(sorted(t for t in node.imu if t in node.truth and before(t) in node.truth))
    times = times[times > 1.5]   # 공중에서 떨어져 착지하는 동안은 뺀다
    if len(times) < 40:
        raise SystemExit(f"비교할 값이 부족합니다. IMU {len(node.imu)}개, 정답 {len(node.truth)}개")
    imu = np.array([node.imu[t] for t in times])
    same_time = np.array([node.truth[t] for t in times])
    truth = np.array([node.truth[before(t)] for t in times])
    print(f"IMU {len(node.imu)}개, 정답과 시각이 같은 것 {len(times)}개, 간격 {np.median(np.diff(times)):.3f}초")

    # 1. 몸의 기울기. 0은 좌우(roll), 1은 앞뒤(pitch)
    measured, true = Rotation.from_quat(imu[:, :4]), Rotation.from_quat(truth[:, 3:])
    angle, true_angle = measured.as_euler("xyz", degrees=True), true.as_euler("xyz", degrees=True)
    gap = np.abs(angle - true_angle)
    late = np.degrees((measured * Rotation.from_quat(same_time[:, 3:]).inv()).magnitude())
    match = np.degrees((measured * true.inv()).magnitude())
    print(f"0. 시각: 같은 시각의 정답과 자세 차이 {late.mean():.2f}도, 한 프레임 전의 정답과는 {match.mean():.2f}도")
    print(f"1. 기울기: 정답과의 차이 평균 좌우 {gap[:, 0].mean():.2f}도, 앞뒤 {gap[:, 1].mean():.2f}도 (최대 {gap[:, :2].max():.2f}도). "
          f"앞뒤 기울기 범위 {true_angle[:, 1].min():.0f}~{true_angle[:, 1].max():.0f}도")

    # 2. 가속도. 정답 자세로 돌려 놓고 평균하면 위쪽으로 9.81만 남아야 한다
    up = true.apply(imu[:, 7:]).mean(axis=0)
    print(f"2. 가속도: 위쪽을 z로 돌린 평균 {np.round(up, 2)} m/s^2 (맞는 값 [0 0 {GRAVITY}])")

    # 3. 회전 속도. 방향(yaw)이 바뀐 양을 IMU로 더한 것과 정답을 비교한다
    turned = np.sum(true.apply(imu[:, 4:7])[1:, 2] * np.diff(times))
    print(f"3. 회전 속도: 더해서 구한 방향 변화 {np.degrees(turned):.0f}도, 정답 {np.degrees(np.diff(np.unwrap(np.radians(true_angle[:, 2]))[[0, -1]])[0]):.0f}도")

    # 4. 출발 전 서 있는 동안, 가속도만으로 수평을 알 수 있는지
    step = np.linalg.norm(np.diff(truth[:, :3], axis=0), axis=1)
    walking = np.nonzero(step > STILL)[0]
    still = slice(0, walking[0] if len(walking) else len(times))
    if times[still].size >= 5:
        tilt = tilt_from_acceleration(imu[still, 7:].mean(axis=0))
        print(f"4. 출발 전 {times[still][0]:.1f}~{times[still][-1]:.1f}초: 가속도만으로 구한 기울기 좌우 {tilt[0]:+.1f}도, 앞뒤 {tilt[1]:+.1f}도 "
              f"(정답 {true_angle[still, 0].mean():+.1f}, {true_angle[still, 1].mean():+.1f})")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
