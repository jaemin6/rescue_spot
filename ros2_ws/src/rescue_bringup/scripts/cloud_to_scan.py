#!/usr/bin/env python3
"""3D LiDAR 점에서 한 높이대만 잘라 2D 스캔(/scan)으로 바꾼다. 2D SLAM의 입력이다."""

import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy

BEAMS = 720   # 한 바퀴를 나누는 칸 수 (0.5도 간격)


class CloudToScan(Node):
    """
    같은 시각의 LiDAR 점과 추정 자세를 짝지어 2D 스캔을 만드는 노드
    """

    def __init__(self):
        super().__init__("cloud_to_scan")

        # 몸통 중심에서 본 높이 범위 (m). 몸통은 바닥에서 약 0.5m 위에 있다
        self.low = self.declare_parameter("low", -0.2).value
        self.high = self.declare_parameter("high", 0.4).value

        # 몸통에서 LiDAR까지의 높이 (m). spot_lidar_ros2.py의 --lidar-height와 같다
        self.lidar_height = self.declare_parameter("lidar_height", 0.2).value

        self.near = self.declare_parameter("range_min", 0.7).value
        self.far = self.declare_parameter("range_max", 20.0).value

        self.clouds = {}   # 자세를 기다리는 점들 {시각: 점}

        self.pub = self.create_publisher(LaserScan, "/scan", 10)
        self.create_subscription(PointCloud2, "/points", self.on_cloud, 10)
        self.create_subscription(Odometry, "/lidar/odom", self.on_odom, 10)

    def on_cloud(self, msg):
        self.clouds[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = msg

        # 짝을 찾지 못한 오래된 점은 버린다
        while len(self.clouds) > 40:
            self.clouds.pop(next(iter(self.clouds)))

    def on_odom(self, msg):
        cloud = self.clouds.pop(
            (msg.header.stamp.sec, msg.header.stamp.nanosec), None)
        q = msg.pose.pose.orientation

        # 위치를 놓치면 자세가 모두 0으로 온다
        if cloud is None or q.x == q.y == q.z == q.w == 0.0:
            return

        points = read_points_numpy(cloud, ("x", "y", "z")).astype(float)
        points = points[np.isfinite(points).all(axis=1)]
        points[:, 2] += self.lidar_height

        # 걸으며 기울어진 만큼 되돌려 수평으로 만든다 (yaw는 그대로 둔다).
        # 그대로 자르면 3도만 기울어도 10m 앞에서 높이가 0.5m 어긋난다
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                          1 - 2 * (q.x ** 2 + q.y ** 2))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        level = np.array([[cp, sp * sr, sp * cr],
                          [0, cr, -sr],
                          [-sp, cp * sr, cp * cr]])
        points = points @ level.T

        # 정해진 높이의 점만 남긴다
        distance = np.hypot(points[:, 0], points[:, 1])
        keep = ((points[:, 2] > self.low) & (points[:, 2] < self.high)
                & (distance > self.near) & (distance < self.far))
        points, distance = points[keep], distance[keep]

        # 방향마다 가장 가까운 점까지의 거리를 고른다
        step = 2 * math.pi / BEAMS
        angle = np.arctan2(points[:, 1], points[:, 0])
        beam = np.floor((angle + math.pi) / step).astype(int) % BEAMS
        ranges = np.full(BEAMS, np.inf)
        np.minimum.at(ranges, beam, distance)

        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        scan.header.frame_id = "base_link"
        scan.angle_min = -math.pi + step / 2
        scan.angle_max = math.pi - step / 2
        scan.angle_increment = step
        scan.range_min = self.near
        scan.range_max = self.far
        scan.ranges = ranges.astype(np.float32).tolist()
        self.pub.publish(scan)


def main():
    rclpy.init()
    node = CloudToScan()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass   # Ctrl+C로 종료
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
