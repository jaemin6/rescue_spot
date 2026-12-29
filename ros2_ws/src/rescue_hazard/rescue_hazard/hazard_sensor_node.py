import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Temperature
from std_msgs.msg import Float32

from rescue_hazard.hazard_model import (
    SensorLag, distance_map, fire_temperature, gas_ppm, is_visible,
    world_to_grid)

# 위험원 위치 (맵 좌표)와 세기. 둘 다 1층에 있다.
# 4-4에서 config/hazards.yaml로 옮길 예정
GAS_POSITION = (12.5, 3.0, 0.3)
GAS_PPM_AT_1M = 8000.0
GAS_SPREAD = 4.0

FIRE_POSITION = (20.4, -4.4, 0.3)
FIRE_RISE_AT_1M = 60.0

AMBIENT = 20.0    # 주변 온도 (°C)
FLOOR2_Z = 2.8    # 2층 바닥 높이 (m)

# 센서 반응 시간 (초). 이 시간이 지나면 차이의 63%를 따라잡는다
GAS_TAU = 10.0
TEMPERATURE_TAU = 5.0


class HazardSensorNode(Node):
    """
    Spot의 정답 위치에서 가스 농도와 온도를 계산해 발행하는 가상 센서 노드
    """

    def __init__(self):
        super().__init__("hazard_sensor")

        # 로봇의 출발 위치 (맵 좌표). 실행할 때 바꿀 수 있다.
        self.declare_parameter("start", [0.0, 0.0, 0.8])
        self.start = self.get_parameter("start").value

        # 누출점에서 모든 칸까지의 거리. 느리므로 시작할 때 한 번만 계산
        self.gas_distance = distance_map(GAS_POSITION)

        self.reset_sensors()

        self.gas_pub = self.create_publisher(Float32, "/hazard/gas_ppm", 10)
        self.temperature_pub = self.create_publisher(
            Temperature, "/hazard/temperature", 10)

        # 위치 메시지가 올 때마다 on_odom 실행
        self.create_subscription(
            Odometry, "/ground_truth/odom", self.on_odom, 10)

    def reset_sensors(self):
        """
        센서를 처음 상태(가스 없음, 주변 온도)로 되돌린다
        """

        self.gas_sensor = SensorLag(GAS_TAU, 0.0)
        self.temperature_sensor = SensorLag(TEMPERATURE_TAU, AMBIENT)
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
            return 0.0, AMBIENT

        # 건물 밖이면 격자 번호를 구할 수 없다
        try:
            gx, gy = world_to_grid(x, y)
        except ValueError:
            return 0.0, AMBIENT

        # 가스는 벽을 돌아서 퍼진다
        gas = gas_ppm(self.gas_distance[gy][gx], GAS_PPM_AT_1M, GAS_SPREAD)

        # 복사열은 직선으로만 전달되므로 벽에 가리면 주변 온도
        temperature = AMBIENT
        if is_visible((x, y), FIRE_POSITION[:2]):
            distance = math.dist((x, y, z), FIRE_POSITION)
            temperature = fire_temperature(distance, FIRE_RISE_AT_1M, AMBIENT)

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
