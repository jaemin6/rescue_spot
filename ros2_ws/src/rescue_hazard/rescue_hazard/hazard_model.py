
import math


def gas_ppm(distance, ppm_at_1m, spread):
    """
    거리에 따른 가스 농도(PPM)를 계산합니다.

    Args:
        distance (float): 센서와 가스 발생 지점 사이의 거리(m)
        ppm_at_1m (float): 1m 거리에서의 가스 농도(PPM)
        spread (float): 가스 확산 계수

    Returns:
        float: 계산된 가스 농도(PPM)
    """

    # 최소 거리는 0.5m로 제한
    distance = max(distance, 0.5)

    # 가스 농도 계산
    ppm = ppm_at_1m * math.exp(-(distance - 1) / spread) / distance

    return ppm


def fire_temperature(distance, rise_at_1m, ambient=20.0):
    """
    거리에 따른 화재 온도를 계산합니다.

    Args:
        distance (float): 화재 발생 지점과의 거리(m)
        rise_at_1m (float): 1m 거리에서의 온도 상승값(°C)
        ambient (float): 주변 기본 온도(°C), 기본값 20도

    Returns:
        float: 계산된 화재 온도(°C)
    """

    # 최소 거리는 0.5m로 제한
    distance = max(distance, 0.5)

    # 화재 온도 계산
    temperature = ambient + rise_at_1m / (distance ** 2)

    return temperature
