# RescueSpot: 붕괴 건물 3D 탐색 및 요구조자 위치 안내

사족보행 로봇 Spot이 화재로 무너진 2층 건물에 들어가 3D 지도를 만들고, 요구조자와 가스 누출을 찾아 "2층, 계단에서 6 m"처럼 위치를 알려 주는 것을 목표로 하는 시뮬레이션 프로젝트다.

![무너진 건물 맵](docs/images/collapsed_building.png)

![입구에서 2층까지 걸으며 LiDAR로 그린 건물](docs/images/walk_upstairs.gif)

*Spot이 직접 학습한 걸음으로 계단을 오르며 LiDAR로 건물을 그린다. 점은 LiDAR가 추정한 위치에 놓았고, 출발 자세만 정답에 맞췄다.*

## 진행 상황

| 단계 | 내용 | 상태 |
|---|---|---|
| 1 | Spot 보행, 3D LiDAR, ROS 2 연결 | 완료 |
| 2 | 1층 기둥이 부러져 한쪽이 내려앉은 2층 건물 맵 | 완료 |
| 3 | LiDAR 위치 추정, 2D SLAM, 3D SLAM, 비교 (1층, 2층 각각) | 완료 |
| 3 | 두 층을 지도 하나로 만들고 IMU로 수평 맞추기 | 완료 |
| 4 | 가스와 온도 가상 센서, 멈춰서 재는 경보 | 완료 |
| 4 | 위험 지도, 누출점 위치 추정 | 예정 |
| - | 스스로 탐색 (Nav2, 프론티어 탐색) | 예정 |
| 5 | 계단 보행 학습 (강화학습), 입구에서 2층까지 걷기 | 진행 중. 정상 걸음으로 계단을 오른다. 입구부터 2층까지 14번 중 14번 완주한다. 2층에서 입구까지는 14번 중 13번 내려오지만, 계단에서 명령보다 거의 세 배 빨라 고치는 중 |
| - | 요구조자 탐지와 위치 보고 | 예정 |

지금은 Spot이 미리 정한 경유점을 시뮬레이터의 정답 위치로 따라 걷는다. SLAM에는 경유점도 정답 위치도 넣지 않는다.

## 지금까지의 결과

| 3D 지도 (색은 높이) | 2D 지도 |
|---|---|
| ![3D 지도](docs/images/slam_3d.png) | ![2D 지도](docs/images/slam_2d.png) |

- **LiDAR 위치 추정:** 1층 50 m를 걷는 동안 평균 오차 6 cm
- **2D SLAM:** 지도의 벽과 실제 물체의 거리 중앙값 약 4 cm. 내려앉은 바닥의 높이는 나타나지 않는다.
- **3D SLAM:** 내려앉은 2층 바닥의 기울기와 높이가 지도에 남는다.
- **두 층을 잇는 3D 지도:** 입구에서 2층까지 걸은 지도에 누운 요구조자 더미 넷이 모두 나온다. 같은 자리의 위아래 층에 있는 두 명도 높이로 나뉜다. 아직 사람을 스스로 찾아내지는 않는다.
- **2D와 3D 비교 (3번 평균):** 위치 오차는 1층에서 2D 11.6 cm, 3D 7.6 cm이고 2층에서 2D 5.8 cm, 3D 3.8 cm. 3D가 더 정확하지만 CPU는 약 5배, 메모리는 9~16배 쓴다. [자세히](docs/03_slam.md)
- **가스 경보:** 가스 센서는 반응이 느려 걸으면서 재면 위험을 놓친다. 1000 ppm을 넘으면 멈춰서 재고, 2500 ppm을 넘으면 경보를 낸다.

## 환경

Ubuntu 22.04, ROS 2 Humble, Isaac Sim 4.5.0 (`~/isaac-sim`), RTX 4070 Laptop 8 GB에서 만들었다.

```bash
sudo apt install ros-humble-rtabmap-ros ros-humble-slam-toolbox ros-humble-nav2-map-server
```

## 빠른 시작

저장소를 `~/rescue_spot`에 둔 것을 기준으로 한다.

```bash
# 빌드
source /opt/ros/humble/setup.bash
cd ~/rescue_spot/ros2_ws && colcon build

# 무너진 건물 1층을 걷는 Spot 보기
~/rescue_spot/isaac/scripts/run_spot_lidar.sh --env collapsed --demo floor1 --follow-cam
```

3D 지도 만들기:

```bash
# 1) 입구에서 2층까지 걸으며 LiDAR와 IMU 녹화 (처음 한 번만, 약 280 MB)
~/rescue_spot/isaac/scripts/record_walk.sh upstairs

# 2) 3D SLAM과 RViz. 2D는 slam_2d.launch.py
source ~/rescue_spot/ros2_ws/install/setup.bash
ros2 launch rescue_bringup slam_3d.launch.py

# 3) 다른 터미널에서 녹화 재생
source /opt/ros/humble/setup.bash
ros2 bag play ~/rescue_spot/data/bags/upstairs -r 0.25 --start-offset 0.7
```

## 폴더

| 위치 | 내용 |
|---|---|
| `isaac/scripts/` | 맵 만들기, Spot 실행, 녹화 |
| `isaac/worlds/` | 건물 맵, 무늬, 정답 좌표 |
| `ros2_ws/src/rescue_bringup/` | 위치 추정과 SLAM의 launch, 설정, RViz 화면 |
| `ros2_ws/src/rescue_hazard/` | 가스와 온도 가상 센서, 경보 |
| `tests/` | 가스와 온도 계산 채점 |
| `docs/` | 단계별 설명 |

## 문서

1. [Spot과 3D LiDAR](docs/01_spot_lidar.md)
2. [무너진 건물 맵](docs/02_collapsed_building.md)
3. [SLAM](docs/03_slam.md)
4. [가스와 온도 센서](docs/04_hazard_sensors.md)
5. [계단 보행 학습](docs/05_stair_training.md)
