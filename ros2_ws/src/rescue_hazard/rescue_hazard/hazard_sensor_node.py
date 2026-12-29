import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class HazardSensorNode(Node):
    """
    Spot의 정답 위치를 받아 맵 좌표로 바꾸는 가상 센서 노드
    """

    def __init__(self):
        super().__init__("hazard_sensor")

        # 로봇의 출발 위치 (맵 좌표). 실행할 때 바꿀 수 있다.
        self.declare_parameter("start", [0.0, 0.0, 0.8])
        self.start = self.get_parameter("start").value

        # 위치 메시지가 올 때마다 on_odom 실행
        self.create_subscription(
            Odometry, "/ground_truth/odom", self.on_odom, 10)

    def on_odom(self, msg):
        # odom은 출발점이 원점이므로 출발 위치를 더해야 맵 좌표가 된다
        position = msg.pose.pose.position

        x = self.start[0] + position.x
        y = self.start[1] + position.y
        z = self.start[2] + position.z

        # 1초에 한 번만 출력
        self.get_logger().info(
            f"맵 좌표: x={x:.2f} y={y:.2f} z={z:.2f}",
            throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = HazardSensorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass   # Ctrl+C로 종료
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
