"""과제 1, 2, 3의 함수를 채점한다. ROS와 Isaac Sim 없이 돌아간다.

사용법: python3 ~/rescue_spot/tests/check_hazard_model.py
아직 만들지 않은 함수는 '대기'로 나온다.
"""

import argparse
import importlib.util
import math
import sys
from pathlib import Path

DEFAULT = Path(__file__).resolve().parent.parent / "ros2_ws/src/rescue_hazard/rescue_hazard/hazard_model.py"
parser = argparse.ArgumentParser()
parser.add_argument("model", nargs="?", type=Path, default=DEFAULT)
path = parser.parse_args().model
if not path.is_file():
    sys.exit(f"파일이 없습니다: {path}")
spec = importlib.util.spec_from_file_location("hazard_model", path)
model = importlib.util.module_from_spec(spec)
spec.loader.exec_module(model)
failed = 0


def near(name, got, want, tolerance):
    if not isinstance(got, (int, float)) or not abs(got - want) <= tolerance:
        raise AssertionError(f"{name}: 기대값 약 {want:.4g}, 나온 값 {got}")


def check(title, function, test):
    global failed
    if not hasattr(model, function):
        print(f"[대기] {title}: {function} 없음")
        return
    try:
        test(getattr(model, function))
        print(f"[통과] {title}")
    except Exception as error:
        failed += 1
        print(f"[실패] {title}\n       {type(error).__name__}: {error}")


def gas(f):
    near("1 m", f(1.0, 8000, 4.0), 8000, 1)
    near("3 m", f(3.0, 8000, 4.0), 8000 * math.exp(-0.5) / 3, 1)
    near("0 m는 0.5 m와 같아야 함", f(0.0, 8000, 4.0), f(0.5, 8000, 4.0), 1e-6)


def fire(f):
    near("1 m", f(1.0, 60, 20), 80, 0.01)
    near("2 m", f(2.0, 60, 20), 35, 0.01)
    near("0 m는 0.5 m와 같아야 함", f(0.0, 60, 20), f(0.5, 60, 20), 1e-6)


def path_length(f):
    leak = (12.5, 3.0)
    # 격자 거리는 실제 최단 거리보다 조금 길게 나온다.
    near("같은 방 안", f(leak, (9.0, 3.0)), 3.5, 0.3)
    near("y=1.5 벽의 구멍으로 복도까지", f(leak, (11.0, 0.0)), 3.5, 0.3)
    near("x=14 벽의 무너진 곳으로 옆방까지", f(leak, (15.0, 3.5)), 2.6, 0.2)
    # 직선은 3 m지만 벽에 막혀 구멍이나 문으로 돌아간다 (실제 최단 거리 5.0 m).
    near("벽 너머로 돌아가기", f((9.5, 3.0), (9.5, 0.0)), 5.2, 0.4)


def lag(cls):
    sensor = cls(tau=10.0, initial=0.0)
    for _ in range(100):
        value = sensor.update(100.0, 0.1)
    near("10초 뒤 63%", value, 63.2, 1.0)
    once = cls(tau=10.0, initial=0.0).update(100.0, 10.0)
    near("dt가 커도 같은 값", once, 63.2, 1.0)
    near("dt=0이면 그대로", cls(tau=10.0, initial=5.0).update(100.0, 0.0), 5.0, 1e-6)


check("과제 1-1 가스 농도", "gas_ppm", gas)
check("과제 1-2 화재 온도", "fire_temperature", fire)
check("과제 2 벽을 돌아가는 거리", "path_distance", path_length)
check("과제 3 센서 반응 지연", "SensorLag", lag)
sys.exit(1 if failed else 0)
