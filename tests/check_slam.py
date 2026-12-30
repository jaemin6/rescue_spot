"""SLAM이 구한 위치를 시뮬레이터의 정답과 비교해 채점한다. 2D와 3D에 똑같이 쓴다.

사용법: SLAM을 켠 뒤 다른 터미널에서 실행하고, 그다음 녹화를 재생한다.
    source /opt/ros/humble/setup.bash
    python3 ~/rescue_spot/tests/check_slam.py
재생이 끝나면(5초 동안 새 위치가 없으면) 점수를 출력하고 끝난다.
"""

import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage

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
        self.last = None     # 마지막으로 위치를 받은 때

        self.create_subscription(Odometry, "/ground_truth/odom", self.on_truth, 100)
        self.create_subscription(Odometry, "/lidar/odom", self.on_odom, 100)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 200)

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


def combine(first, second):
    """좌표 변환 두 개를 잇는다. (위치, 자세)를 돌려준다."""
    a, b = Rotation.from_quat(first[:, 4:]), Rotation.from_quat(second[:, 4:])
    return first[:, 1:4] + a.apply(second[:, 1:4]), a * b


def position_errors(truth, position, rotation):
    """출발할 때의 위치와 방향만 맞춘 뒤, 정답과의 거리 (평면, 3D)와 방향 차이[도]를 구한다."""
    true_rotation = Rotation.from_quat(truth[:, 4:])
    align = true_rotation[0] * rotation[0].inv()
    moved = align.apply(position - position[0]) + truth[0, 1:4]
    gap = moved - truth[:, 1:4]
    turn = np.degrees((align * rotation * true_rotation.inv()).magnitude())
    return np.hypot(gap[:, 0], gap[:, 1]), np.linalg.norm(gap, axis=1), turn


def check_position(node):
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
        for label, error in ((f"{name} 평면", flat), (f"{name} 3D", full)):
            print(f"{label:<16}{error.mean() * 100:8.1f}{error.max() * 100:8.1f}{error[-1] * 100:8.1f}   {turn.mean():.2f}")


def main():
    rclpy.init()
    node = Recorder()
    print("녹화 재생을 기다립니다. (Ctrl+C로 멈추면 그때까지로 채점)", flush=True)
    try:
        while node.last is None or time.monotonic() - node.last < WAIT:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    check_position(node)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
