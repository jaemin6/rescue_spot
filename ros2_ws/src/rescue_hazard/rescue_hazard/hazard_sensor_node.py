import math

import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Temperature
from std_msgs.msg import Float32

from rescue_hazard.hazard_model import (
    SensorLag, distance_map, fire_temperature, gas_ppm, is_visible,
    world_to_grid)

FLOOR2_Z = 2.8    # 2층 바닥 높이 (m)


class HazardSensorNode(Node):
    """
    Spot의 정답 위치에서 가스 농도와 온도를 계산해 발행하는 가상 센서 노드
    """

    def __init__(self):
        super().__init__("hazard_sensor")

        # 로봇의 출발 위치 (맵 좌표). 실행할 때 바꿀 수 있다.
        self.declare_parameter("start", [0.0, 0.0, 0.8])
        self.start = self.get_parameter("start").value

        # 위험원 정보는 config/hazards.yaml에서 읽는다
        number = Parameter.Type.DOUBLE
        numbers = Parameter.Type.DOUBLE_ARRAY

        self.ambient = self.load("ambient", number)

        self.gas_position = self.load("gas.position", numbers)
        self.gas_ppm_at_1m = self.load("gas.ppm_at_1m", number)
        self.gas_spread = self.load("gas.spread", number)
        self.gas_tau = self.load("gas.tau", number)

        self.fire_position = self.load("fire.position", numbers)
        self.fire_rise_at_1m = self.load("fire.rise_at_1m", number)
        self.fire_tau = self.load("fire.tau", number)

        # 거리 계산이 1층 전용이므로 2층 위험원은 막는다
        for position in (self.gas_position, self.fire_position):
            if len(position) != 3 or position[2] >= FLOOR2_Z:
                raise SystemExit(
                    f"위험원 위치는 1층의 [x, y, z]여야 합니다: {list(position)}")

        # 누출점에서 모든 칸까지의 거리. 느리므로 시작할 때 한 번만 계산
        self.gas_distance = distance_map(self.gas_position)

        self.reset_sensors()

        self.gas_pub = self.create_publisher(Float32, "/hazard/gas_ppm", 10)
        self.temperature_pub = self.create_publisher(
            Temperature, "/hazard/temperature", 10)

        # 위치 메시지가 올 때마다 on_odom 실행
        self.create_subscription(
            Odometry, "/ground_truth/odom", self.on_odom, 10)

    def load(self, name, value_type):
        """
        설정 파일의 값을 읽는다. 값이 없으면 안내하고 끝낸다
        """

        self.declare_parameter(name, value_type)

        try:
            return self.get_parameter(name).value
        except ParameterUninitializedException:
            raise SystemExit(
                f"설정값 {name}이(가) 없습니다. "
                "--params-file로 config/hazards.yaml을 지정하세요.")

    def reset_sensors(self):
        """
        센서를 처음 상태(가스 없음, 주변 온도)로 되돌린다
        """

        self.gas_sensor = SensorLag(self.gas_tau, 0.0)
        self.temperature_sensor = SensorLag(self.fire_tau, self.ambient)
        self.last_time = None   # 이전 메시지의 시각 (초)

    def elapsed(self, stamp):
        """
        이전 메시지부터 흐른 시간(초)을 메시지 시각의 차이로 계산
        """

        now = stamp.sec + stamp.nanosec * 1e-9

        # 시각이 뒤로 갔으면 시뮬레이션을 다시 시작한 것이다
        if self.last_time is not None and now < self.last_time:
            self.reset_sensors()

        # 첫 메시지는 비교할 이전 시각이 없다
        dt = 0.0 if self.last_time is None else now - self.last_time
        self.last_time = now

        return dt

    def measure(self, x, y, z):
        """
        맵 좌표 (x, y, z)에서의 실제 가스 농도(PPM)와 온도(°C)를 계산
        """

        # 2층이면 1층 위험원의 영향을 받지 않는다
        if z >= FLOOR2_Z:
            return 0.0, self.ambient

        # 건물 밖이면 격자 번호를 구할 수 없다
        try:
            gx, gy = world_to_grid(x, y)
        except ValueError:
            return 0.0, self.ambient

        # 가스는 벽을 돌아서 퍼진다
        gas = gas_ppm(
            self.gas_distance[gy][gx], self.gas_ppm_at_1m, self.gas_spread)

        # 복사열은 직선으로만 전달되므로 벽에 가리면 주변 온도
        temperature = self.ambient
        if is_visible((x, y), self.fire_position[:2]):
            distance = math.dist((x, y, z), self.fire_position)
            temperature = fire_temperature(
                distance, self.fire_rise_at_1m, self.ambient)

        return gas, temperature

    def on_odom(self, msg):
        # odom은 출발점이 원점이므로 출발 위치를 더해야 맵 좌표가 된다
        position = msg.pose.pose.position

        x = self.start[0] + position.x
        y = self.start[1] + position.y
        z = self.start[2] + position.z

        true_gas, true_temperature = self.measure(x, y, z)

        # 센서는 참값을 천천히 따라간다
        dt = self.elapsed(msg.header.stamp)
        gas = self.gas_sensor.update(true_gas, dt)
        temperature = self.temperature_sensor.update(true_temperature, dt)

        # 가스 농도 발행
        self.gas_pub.publish(Float32(data=gas))

        # 온도 발행. 측정 시각은 위치 메시지의 시각을 그대로 쓴다
        temperature_msg = Temperature()
        temperature_msg.header.stamp = msg.header.stamp
        temperature_msg.header.frame_id = "base_link"
        temperature_msg.temperature = temperature
        self.temperature_pub.publish(temperature_msg)

        # 1초에 한 번만 출력
        self.get_logger().info(
            f"맵 좌표: x={x:.2f} y={y:.2f} z={z:.2f} | "
            f"가스 {gas:.0f} ppm (참값 {true_gas:.0f}), "
            f"온도 {temperature:.1f} °C (참값 {true_temperature:.1f})",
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
