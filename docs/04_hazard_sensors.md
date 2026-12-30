# 화재·가스 감지 센서 (직접 만들기)

Spot이 걸어 다니며 가스 농도와 온도를 재고, 위험하면 경보를 내고, 누출점의 위치까지 추정하는 것이 목표다.

## 방식

Isaac Sim 문서의 [센서 목록](https://docs.isaacsim.omniverse.nvidia.com/latest/sensors/index.html)에는 가스 센서와 온도 센서가 없다(최신 버전 문서 기준). 그래서 센서 값을 계산하는 노드를 직접 만든다.

| 방법 | 판단 |
|---|---|
| **직접 만든 가상 센서 노드** | 채택. 가볍고, 정답을 알고 있어 채점할 수 있다 |
| [GADEN](https://github.com/MAPIRlab/gaden) (ROS용 가스 확산 시뮬레이터) | 바람까지 계산해 더 사실적이다. 건물 모델과 바람 계산을 따로 준비해야 해서, 나중에 비교 대상으로 쓴다 |
| [Omniverse Flow](https://docs.omniverse.nvidia.com/extensions/latest/ext_fluid-dynamics/using.html) (불과 연기 효과) | 화면에 불을 보여 주는 용도로만 쓴다. 4.5.0에서 되는지는 아직 확인하지 않았다 |

```
/ground_truth/odom ─→ [가상 센서 노드] ─→ /hazard/gas_ppm, /hazard/temperature
                        위험원 위치를 안다              │
SLAM의 TF (map→base_link) ───────────────→ [경보·위치 추정 노드]
                                           위험원 위치를 모른다
```

**규칙:** 정답 위치와 위험원 위치는 가상 센서 노드만 쓴다. 경보와 위치 추정 노드는 센서 값과 SLAM 위치만 쓴다. 이 규칙을 어기면 답을 보고 푸는 셈이 된다.

## 준비

```bash
source /opt/ros/humble/setup.bash
cd ~/rescue_spot/ros2_ws/src
ros2 pkg create rescue_hazard --build-type ament_python --dependencies rclpy nav_msgs sensor_msgs std_msgs
```

계산 함수는 `rescue_hazard/rescue_hazard/hazard_model.py`에 모은다. ROS를 import하지 않아야 시뮬레이터 없이 채점할 수 있다.

```bash
python3 ~/rescue_spot/tests/check_hazard_model.py
```

## 과제 1. 거리로 농도와 온도 계산

```python
def gas_ppm(distance, ppm_at_1m, spread): ...
def fire_temperature(distance, rise_at_1m, ambient=20.0): ...
```

- **가스:** `농도 = ppm_at_1m × exp(-(거리 - 1) / spread) / 거리`. 한 점에서 계속 새는 가스는 퍼지면서 1/거리로 옅어지고, 환기로 빠져나가는 만큼 exp로 더 줄어든다. `spread`[m]가 작을수록 환기가 잘 되는 곳이다.
- **온도:** `온도 = ambient + rise_at_1m / 거리²`. 불의 복사열이 퍼지는 면적이 거리의 제곱으로 커지기 때문이다.
- 거리가 0이면 값이 무한대가 된다. 0.5 m보다 가까우면 0.5 m로 계산한다.
- 검산: `gas_ppm(3, 8000, 4)`는 약 1617, `fire_temperature(2, 60)`는 35다.

둘 다 실제 확산을 단순하게 줄인 식이다. 바람과 연기층은 들어 있지 않다.

## 과제 2. 벽을 돌아가는 거리

과제 1을 그대로 쓰면 가스가 벽을 뚫는다. 예를 들어 누출점이 (9.5, 3.0)이고 로봇이 벽 너머 복도 (9.5, 0)에 있을 때:

| 거리 재는 법 | 거리 | 농도 (8000 ppm, spread 4) |
|---|---|---|
| 직선 (벽 통과) | 3.0 m | 약 1620 ppm |
| 문이나 구멍으로 돌아감 | 5.0 m | 약 590 ppm |

실제 누출점 (12.5, 3.0)은 무너진 벽의 구멍 바로 뒤라, 가스가 복도로 곧장 나온다.

```python
def path_distance(a, b): ...   # a, b는 1층의 (x, y)
```

- 1층을 0.1 m 칸으로 나누고, 벽이 지나는 칸을 막은 뒤 최단 거리를 찾는다(Dijkstra).
- 벽 위치는 `build_collapsed_building.py`의 `structure()`에 있는 `b.wall("Floor1", ...)`에서 읽는다. y=1.5 벽(문 2개, 무너진 구멍 x 11.5~13.0), x=14 벽(무너진 곳 y 3.0~4.2), 내려앉은 바닥에 눌려 막힌 y=-1.5 벽의 동쪽 끝(x 17.6~), 외벽이면 충분하다. 낮게 남은 벽은 가스가 넘어가므로 뚫린 것으로 본다. 외벽의 창문은 막힌 것으로 본다.
- 힌트: 이웃을 상하좌우 4칸만 보면 거리가 크게 부풀려진다. 대각선까지 8칸을 본다.
- 힌트: 매번 계산하면 느리다. 위험원에서 모든 칸까지의 거리를 시작할 때 한 번만 구해 둔다.
- 복사열은 가스와 달리 문을 돌아오지 않는다. 벽에 가리면 `ambient`로 두는 것이 맞는다.
- 윗부분만 무너진 y=-1.5 벽(x 7.6~14.8, 17.2~)은 가스는 넘어가지만 불은 가린다. 그래서 `is_wall`과 따로 `is_low_wall`에 둔다. 잔해 덩어리, 기둥, 무너진 바닥의 구멍으로 빠져나가는 가스는 계산하지 않는다.

맵을 고치면 벽 목록도 같이 고친다.

## 과제 3. 진짜 센서처럼 만들기

```python
class SensorLag:
    def __init__(self, tau, initial=0.0): ...
    def update(self, true_value, dt): ...   # 센서가 보여주는 값
```

- 가스 센서는 농도가 바뀌어도 천천히 따라간다. `tau`초가 지나면 차이의 63%를 따라잡는다.
- 힌트: 새 값 = 이전 값 + (참값 - 이전 값) × (1 - exp(-dt / tau))
- 그다음 잡음을 더한다. 잡음은 채점하지 않는다.

이 지연이 실제로 문제를 만든다. 누출점 (12.5, 3.0)을 두고 `floor1` 경로를 0.6 m/s로 멈추지 않고 지나가는 것으로 계산하면, 참값은 최고 약 7200 ppm인데 `tau=10`인 센서는 약 1800 ppm까지만 오르고, 최고점도 약 1.5 m 지나서 나온다. 5000 ppm 경보라면 놓친다. 어떻게 해결할지가 이 과제의 핵심이다.

## 과제 4. ROS 2 노드로 연결

- 구독: `/ground_truth/odom` (`nav_msgs/Odometry`)
- 발행: `/hazard/temperature` (`sensor_msgs/Temperature`, 단위 °C), `/hazard/gas_ppm` (`std_msgs/Float32`, ROS 2 기본 메시지에는 가스용이 없다)
- 위험원의 위치와 세기는 코드가 아니라 `config/hazards.yaml`에 둔다.
- `use_sim_time`을 켜고, `dt`는 odom 메시지의 시각 차이로 구한다. 컴퓨터가 느려도 결과가 같아진다.
- **함정:** odom의 원점은 로봇의 시작 위치다. 맵 좌표로 바꾸려면 `collapsed_building.json`의 `starts` 값을 더한다. 입구에서 시작하면 x, y가 0이라 잘못 짜도 티가 나지 않고, `--start floor2`에서 틀어진다.
- **층:** 과제 2의 거리는 1층 전용이다. 우선 로봇과 위험원의 층이 다르면 0 ppm, 주변 온도로 둔다.

실행 (`colcon build`와 `source install/setup.bash`를 한 뒤):

```bash
ros2 run rescue_hazard hazard_sensor --ros-args --params-file ~/rescue_spot/ros2_ws/src/rescue_hazard/config/hazards.yaml
# --start floor2로 시작했다면 뒤에 추가: -p start:="[11.0, -0.3, 3.6]"
```

확인: `ros2 topic echo /hazard/gas_ppm`, `ros2 run rqt_plot rqt_plot /hazard/gas_ppm/data`

## 과제 5. 경보와 위치 추정

- SLAM 위치와 센서 값을 짝지어 RViz에 색으로 표시한다(위험 지도).
- 누출점을 추정하고 `hazards.yaml`의 정답과 비교해 오차[m]를 잰다.
- 경보 기준은 직접 정한다. 참고값:

| 항목 | 값 | 출처 |
|---|---|---|
| 메탄 폭발 하한 | 5% = 50,000 ppm | [Honeywell](https://automation.honeywell.com/content/dam/his-sandbox/products/gas-and-flame-detection/documents/Application-Note-202_The-ABC27s-Of-Gases-In-The-Industry_04-99.pdf) |
| 일산화탄소 즉시 위험 농도(IDLH) | 1,200 ppm | [NIOSH](https://www.cdc.gov/niosh/idlh/630080.html) |

위의 5000 ppm은 메탄 폭발 하한의 10%로 잡은 예시다.

### 경보 노드 (멈춰서 재기)

`/hazard/gas_ppm`이 의심 기준을 넘으면 멈춰서 재고, 경보 기준을 넘으면 경보를 낸다. 기준값은 `config/alarm.yaml`에 있다.

- 발행: `/hazard/state` (`std_msgs/String`: NORMAL, CHECKING, ALARM), `/hazard/stop` (`std_msgs/Bool`: 재는 동안 true)
- `spot_lidar_ros2.py`가 `/hazard/stop`을 받아 true인 동안 Spot을 세운다. 자동 보행과 `/cmd_vel` 조종에 모두 적용된다.

```bash
ros2 run rescue_hazard hazard_alarm --ros-args --params-file ~/rescue_spot/ros2_ws/src/rescue_hazard/config/alarm.yaml
```

## 직접 정할 것

- 위험원 위치. 예시는 가스 (12.5, 3.0, 0.3), 화재 (20.4, -4.4, 0.3)이고 모두 1층이다.
- 가스 종류와 세기, 경보 기준
- 과제 3의 지연을 해결하는 방법
