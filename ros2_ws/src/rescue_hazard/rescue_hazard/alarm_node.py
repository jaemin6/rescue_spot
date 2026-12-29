import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from rescue_hazard.alarm_logic import AlarmLogic


class AlarmNode(Node):
    """
    가스 센서 값만 보고 경보 상태와 정지 신호를 발행하는 노드

    정답 위치와 위험원 위치는 쓰지 않는다
    """

    def __init__(self):
        super().__init__("hazard_alarm")

        # 기준값은 config/alarm.yaml에서 바꿀 수 있다
        self.suspect = self.declare_parameter("suspect", 1000.0).value
        self.alarm = self.declare_parameter("alarm", 2500.0).value
        self.wait = self.declare_parameter("wait", 30.0).value

        self.reset()

        self.state_pub = self.create_publisher(String, "/hazard/state", 10)
        self.stop_pub = self.create_publisher(Bool, "/hazard/stop", 10)

        self.create_subscription(
            Float32, "/hazard/gas_ppm", self.on_gas, 10)

    def reset(self):
        """
        경보를 처음 상태로 되돌린다
        """

        self.logic = AlarmLogic(self.suspect, self.alarm, self.wait)
        self.last_time = None   # 이전 메시지를 받은 시각 (초)

    def on_gas(self, msg):
        # use_sim_time을 켜면 시뮬레이션 시각(/clock)이 나온다
        now = self.get_clock().now().nanoseconds * 1e-9

        # 시각이 뒤로 갔으면 시뮬레이션을 다시 시작한 것이다
        if self.last_time is not None and now < self.last_time:
            self.reset()
        self.last_time = now

        before = self.logic.state
        state = self.logic.update(msg.data, now)

        self.state_pub.publish(String(data=state))

        # 멈춰서 재는 동안에만 정지
        self.stop_pub.publish(Bool(data=state == "CHECKING"))

        # 상태가 바뀔 때만 출력
        if state != before:
            text = f"{before} -> {state} | 가스 {msg.data:.0f} ppm"
            if state == "ALARM":
                self.get_logger().warning(text)
            else:
                self.get_logger().info(text)


def main():
    rclpy.init()
    node = AlarmNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass   # Ctrl+C로 종료
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
