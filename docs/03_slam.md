# 3단계: SLAM

정답 위치 없이 LiDAR만으로 Spot의 위치를 구하고 지도를 만든다. 2D와 3D로 각각 만들어 비교한다.

```
/points ─→ [icp_odometry] ─→ /lidar/odom, TF odom→base_link ─┬→ 2D SLAM (slam_toolbox)
                                                             └→ 3D SLAM (rtabmap)
```

## 1. LiDAR 위치 추정

새 스캔을 지금까지 쌓은 점들에 맞춰 보며(ICP) 얼마나 움직였는지 구한다. 설정은 `ros2_ws/src/rescue_bringup/config/lidar_odometry.yaml`에 있다.

처음 한 번 빌드한다.

```bash
source /opt/ros/humble/setup.bash
cd ~/rescue_spot/ros2_ws && colcon build --packages-select rescue_bringup
```

실행 (터미널 2개). `--no-gt-tf`를 빼면 정답 TF와 추정 TF가 겹쳐 위치가 튄다.

```bash
# 1) 시뮬레이션
~/rescue_spot/isaac/scripts/run_spot_lidar.sh --env collapsed --demo floor1 --no-gt-tf

# 2) 위치 추정과 RViz
source ~/rescue_spot/ros2_ws/install/setup.bash
ros2 launch rescue_bringup lidar_odometry.launch.py
```

### 결과

추정 위치를 `/ground_truth/odom`과 비교했다. 첫 위치와 방향만 맞추고 잰 3D 거리다. 경로마다 한 번씩 쟀다.

| 경로 | 걸은 거리 | 평균 오차 | 최대 오차 | 끝 오차 |
|---|---|---|---|---|
| `floor1` | 50 m | 6 cm | 12 cm | 8 cm |
| `floor2` | 31 m | 4 cm | 7 cm | 5 cm |

위는 Spot이 착지한 뒤(2초부터)의 값이다. Spot은 공중에서 떨어지며 시작하는데, 이때부터 재면 높이가 약 10 cm 어긋난 채 시작해 평균 오차가 22 cm, 13 cm로 커진다.

## 2. 녹화

2D와 3D를 공정하게 비교하려고, Spot이 한 번 걷는 동안의 LiDAR 데이터를 녹화해 두 SLAM에 똑같이 넣는다. 경유점과 정답 위치는 Spot을 걷게 하는 데만 쓰고 SLAM에는 넣지 않는다.

```bash
~/rescue_spot/isaac/scripts/record_walk.sh floor1     # data/bags/floor1에 저장 (약 630 MB, git에는 올리지 않음)
```

## 3. 2D SLAM

3D 점에서 바닥 위 약 0.3~0.9 m만 잘라 2D 스캔으로 바꾸고(`cloud_to_scan.py`), `slam_toolbox`로 평면 지도를 만든다. 자르기 전에 걸으며 기울어진 만큼 되돌린다. 설정은 `config/slam_2d.yaml`에 있다.

```bash
# 터미널 1
source ~/rescue_spot/ros2_ws/install/setup.bash
ros2 launch rescue_bringup slam_2d.launch.py

# 터미널 2: 녹화 재생. 앞의 0.7초(공중에서 떨어지는 구간)는 건너뛴다
source /opt/ros/humble/setup.bash
ros2 bag play ~/rescue_spot/data/bags/floor1 -r 0.5 --start-offset 0.7

# 지도 저장 (SLAM을 끄기 전에)
ros2 run nav2_map_server map_saver_cli -f ~/rescue_spot/maps/floor1_2d
```

녹화할 때 시뮬레이션이 실제 시간보다 약 3배 빨랐으므로, `-r 0.5`로 재생해도 Spot은 실제보다 빠르게 움직인다.

### 결과

![2D 지도](images/slam_2d.png)

왼쪽은 SLAM이 만든 지도, 오른쪽은 그 벽을 실제 건물(회색, 요구조자 제외)에 겹친 것이다. 초록 선은 Spot이 걸은 길이다. 같은 녹화를 두 번 넣었다.

| | 1회 | 2회 |
|---|---|---|
| 평면 위치 오차 평균 / 최대 | 13 / 26 cm | 15 / 30 cm |
| LiDAR 위치 추정만 썼을 때 | 12 / 22 cm | 12 / 22 cm |
| 지도의 벽과 실제 물체의 거리 (중앙값) | 4.5 cm | 3.8 cm |
| 20 cm 안에 있는 벽 칸 | 97% | 94% |

- 이 경로에서는 2D SLAM이 위치 오차를 줄이지 못했다. LiDAR 위치 추정이 이미 정확해서 고칠 것이 적었다.
- 내려앉은 2층 바닥은 x 17~18의 벽처럼 나온다. 높이가 얼마인지, 밑에 빈틈이 있는지는 지도에 남지 않는다.
- V1과 V3이 있는 곳은 지도에 나오지 않는다. 3D 점에는 이 자리에 바닥 높이와 2층 바닥 높이의 점이 모두 있다.

## 4. 3D SLAM

3D 점을 자르지 않고 그대로 `rtabmap`에 넣는다. 지나온 자리마다 스캔을 남기고, 되돌아오면 예전 스캔과 맞춰 쌓인 오차를 고친다. 설정은 `config/slam_3d.yaml`에 있다.

```bash
# 터미널 1. 터미널 2의 녹화 재생은 2D와 같다
source ~/rescue_spot/ros2_ws/install/setup.bash
ros2 launch rescue_bringup slam_3d.launch.py
```

![3D 지도](images/slam_3d.png)

색은 높이다(바닥은 주황, 천장은 보라). 오른쪽에서 천장이 파랑, 초록으로 꺼지는 곳이 내려앉은 2층 바닥이다. 지도는 `~/.ros/rescue_slam_3d.db`에 저장되고, 실행할 때마다 새로 만든다.

## 5. 채점

SLAM을 켠 뒤 다른 터미널에서 채점을 켜고 녹화를 재생한다. 재생이 끝나면 점수가 나온다.

```bash
# 정답 점 만들기 (처음 한 번, 맵을 바꾸면 다시)
~/isaac-sim/python.sh ~/rescue_spot/isaac/scripts/export_map_surface.py

source /opt/ros/humble/setup.bash
python3 ~/rescue_spot/tests/check_slam.py
```

- **위치 오차:** 출발할 때의 위치와 방향만 맞추고 잰, 정답과의 거리
- **지도 오차:** 지도의 점에서 가장 가까운 실제 물체까지의 거리. 지도에 빠진 곳은 점수에 나타나지 않는다.

## 6. 2D와 3D 비교 (1층)

같은 녹화(`floor1`, 49 m)를 2D와 3D에 3번씩 넣었다. 값은 3번의 평균이고 괄호는 범위다.

| | 2D (`slam_toolbox`) | 3D (`rtabmap`) |
|---|---|---|
| 평면 위치 오차, 평균 | 11.6 cm (11.1~12.3) | **7.6 cm** (7.0~8.0) |
| 평면 위치 오차, 최대 | 25.9 cm (25.4~26.7) | **14.4 cm** (13.1~15.1) |
| 평면 위치 오차, 끝 | 9.2 cm (9.1~9.3) | 8.2 cm (7.7~9.0) |
| 바탕이 된 LiDAR 위치 추정, 평균 | 8.1 cm (7.2~9.4) | 7.7 cm (7.2~8.0) |
| 지도 오차 중앙값, 같은 높이(0.3~0.9 m) | 4.8 cm (4.5~5.5) | **1.8 cm** (1.6~1.9) |
| 지도 오차 중앙값, 전체 | - | 3.0 cm (2.3~4.2) |
| CPU 시간 | **4초** | 22초 |
| 최대 메모리 | **67 MB** | 1.1 GB |

CPU와 메모리는 `slam_toolbox`와 `rtabmap`만 쟀다. 두 방식이 함께 쓰는 LiDAR 위치 추정과, 2D의 스캔 변환 노드는 뺐다.

### 지도에 남는 것

3D 지도 하나를 골라 확인했다.

| | 2D | 3D |
|---|---|---|
| 내려앉은 2층 바닥 | 벽처럼 나옴. 높이 없음 | 높이 약 0.5~2.6 m가 남음 (실제 바닥과의 거리 중앙값 2.9 cm). 넓이의 약 절반만 보임 |
| V2 (1층) | 팔 일부 | 몸 |
| V1 (1층) | 나오지 않음 | 몸 일부 (점 35개) |
| V3 (V1 바로 위) | 나오지 않음 | **몸은 나오지 않음.** 받치는 바닥만 조금 나옴 |

### 알게 된 것

- **이 경로에서는 3D가 위치와 지도 모두 더 정확했다.** 3번 모두 그랬다.
- 2D SLAM의 평균 위치 오차는 바탕이 된 LiDAR 위치 추정보다 매번 컸다. 3D SLAM은 평균은 그대로 두고 끝 오차만 줄였다.
- 대신 3D는 CPU를 약 5배, 메모리를 약 16배 쓴다.
- 1층의 이 경로에서는 V3이 LiDAR에 거의 보이지 않는다.

## 7. 2D와 3D 비교 (2층)

`floor2` 녹화(30 m)로 1층과 똑같이 3번씩 돌렸다. Spot이 아직 계단을 오르지 못해 2층에서 시작했고, 무너지지 않은 서쪽만 걸었다.

```bash
~/rescue_spot/isaac/scripts/record_walk.sh floor2
ros2 bag play ~/rescue_spot/data/bags/floor2 -r 0.5 --start-offset 0.7
python3 ~/rescue_spot/tests/check_slam.py --start floor2
```

| | 2D (`slam_toolbox`) | 3D (`rtabmap`) |
|---|---|---|
| 평면 위치 오차, 평균 | 5.8 cm (5.7~6.0) | **3.8 cm** (3.8~3.9) |
| 평면 위치 오차, 최대 | 11.2 cm (11.1~11.3) | **8.8 cm** (8.7~9.0) |
| 평면 위치 오차, 끝 | 8.3 cm (7.8~8.7) | **3.0 cm** (2.7~3.6) |
| 바탕이 된 LiDAR 위치 추정, 평균 | 4.8 cm (4.8~4.8) | 4.1 cm (3.9~4.2) |
| 지도 오차 중앙값, 같은 높이(0.3~0.9 m) | 4.7 cm (4.6~4.8) | **0.9 cm** (0.9~0.9) |
| 지도 오차 중앙값, 전체 | - | 2.1 cm (2.0~2.2) |
| CPU 시간 | **2초** | 10초 |
| 최대 메모리 | **60 MB** | 540 MB |

2층에서도 3D가 3번 모두 더 정확했다. 2D SLAM은 여기서도 LiDAR 위치 추정보다 오차가 컸다.

## 8. 두 층의 3D 지도에 나온 것

층마다 3D 지도를 하나씩 골라, 요구조자 더미의 몸에 해당하는 지도 점을 셌다.

| 더미 | 1층 지도 | 2층 지도 |
|---|---|---|
| V1 (1층, 내려앉은 바닥 밑) | 35개 | 0 |
| V2 (1층) | 418개 | 0 |
| V3 (V1 바로 위, 내려앉은 바닥 위) | 0 | 195개 |
| V4 (2층 서쪽 방) | 0 | 434개 |

- 더미 네 개가 모두 두 지도 중 하나에는 나온다. V1은 1층 지도에만, V3은 2층 지도에만 있다.
- **한 지도 안에서 V1과 V3을 위아래로 나누어 보여 주지는 못했다.** 두 지도를 합쳐야 한다.
- 내려앉은 바닥은 1층에서 넓이의 48%(밑면), 2층에서 50%(윗면)가 보인다. 합치면 82%지만 **겹치는 곳은 16%** 뿐이다. 겹치는 곳도 1층은 밑면, 2층은 윗면을 본 것이라, 겹치는 모양만으로 두 지도를 맞추기는 어려울 수 있다.
- 위의 점 개수와 넓이는 두 지도를 정답의 출발 위치에 놓고 잰 채점용 값이다. SLAM이 스스로 두 층을 이은 것이 아니다.

## 9. 두 층을 지도 하나로 (진행 중)

지금까지는 1층과 2층을 따로 녹화해 지도가 두 개였다. Spot이 계단을 오를 수 있게 됐으므로([5단계](05_stair_training.md)), 입구에서 2층까지 이어 걷는 것을 녹화해 지도 하나로 만든다.

| 순서 | 내용 | 상태 |
|---|---|---|
| 1 | 입구에서 2층까지 녹화 | 완료 |
| 2 | 계단에서도 LiDAR 위치 추정이 맞는지 확인 | 완료 |
| 3 | 3D 지도를 만들고 채점 | 예정 |

### 녹화

```bash
~/rescue_spot/isaac/scripts/record_walk.sh upstairs   # data/bags/upstairs에 저장 (약 280 MB, git에는 올리지 않음)
```

- **`record_walk.sh`에서 바뀐 것:** `upstairs` 경로는 계단 정책으로 걷는다. Spot이 넘어지면 녹화를 끝낸다. 전에는 넘어지면 경로가 끝나지 않아 계속 기다렸을 것이다. 넘어지는 경우를 실제로 시험해 보지는 않았다.
- **결과:** 한 번에 끝까지 걸었다. 시뮬레이션 시간 49초, 걸은 거리 24 m, 스캔 980개. 스캔은 0.05초 간격으로 이어지고 빠진 것이 없다. 높이는 계단을 지나며 2.8 m 올라간다.

### 계단에서 LiDAR 위치 추정

- **왜:** 계단에서는 몸이 기울고 흔들리며 높이가 2.8 m 바뀐다. 위치가 틀리면 2층이 엉뚱한 높이에 그려진다.
- **추가한 함수:** `check_slam.py`의 `print_by_floor()`. 계단을 오른 녹화면 1층, 계단, 2층으로 나누어 오차를 보여 준다.
- **결과:** 설정은 바꾸지 않았다. 출발 위치와 방향만 맞추고 잰 3D 거리다.

| 재생 | 처리한 스캔 | 전체 평균 | 1층 | 계단 | 2층 | 최대 | 2층 높이 차이 |
|---|---|---|---|---|---|---|---|
| `-r 0.5`, 3개 동시에 | 683~705 | 6.2~9.2 cm | 4.6~5.8 | 7.1~10.7 | 8.0~13.1 | 20~27 cm | -2.8 ~ -9.4 cm |
| `-r 0.5`, 하나만 | 874 | 7.7 cm | 5.1 | 8.9 | 11.3 | 22 cm | -2.0 cm |
| **`-r 0.25`, 두 번** | **948** | **7.0 cm** | 5.0 | 7.9 | 10.1 | 21 cm | -4.0 cm |

`-r 0.25`의 두 번은 결과가 같았다.

- **배운 점:** 계단에서 위치를 잃지 않았고, 갑자기 틀어지는 곳도 없었다. 오차는 걸을수록 조금씩 쌓인다.
- **헤맨 것:** 처음에 3개를 동시에 돌리니 스캔의 약 30%를 놓쳤고 결과도 매번 달랐다. 녹화가 실제보다 2.8배 빠르게 되어 있어 `-r 0.5`도 실제보다 1.4배 빠르다. 이 녹화는 `-r 0.25`로 재생하는 것이 좋다.
- **아직 모르는 것:** 최대 오차 21 cm가 난 순간의 원인은 따로 보지 않았다.

### 녹화를 GIF로

![입구에서 2층까지 걸으며 쌓은 LiDAR 점](images/walk_upstairs.gif)

LiDAR 점을 LiDAR가 추정한 위치에 쌓은 것이다. 흰 점은 지금 스캔, 주황 선은 Spot이 걸은 길이다. 낮은 곳은 파랑, 높은 곳은 노랑이다. 안이 보이도록 천장과 앞쪽 벽은 그리지 않았다.

```bash
# 터미널 1: 위치 추정
source ~/rescue_spot/ros2_ws/install/setup.bash
ros2 launch rescue_bringup lidar_odometry.launch.py rviz:=false

# 터미널 2: 채점하며 추정 위치를 저장
source /opt/ros/humble/setup.bash
python3 ~/rescue_spot/tests/check_slam.py --save-odom /tmp/upstairs.npy

# 터미널 3: 재생
source /opt/ros/humble/setup.bash
ros2 bag play ~/rescue_spot/data/bags/upstairs -r 0.25 --start-offset 0.7

# 끝나면 GIF 만들기 (약 20초)
python3 ~/rescue_spot/isaac/scripts/bag_to_gif.py ~/rescue_spot/data/bags/upstairs /tmp/upstairs.npy walk.gif
```

- **틀린 것 (`make gif from recorded lidar points`):** 처음 만든 GIF에서는 Spot이 2.8 m가 아니라 2.3~2.4 m만 오른 것으로 나왔다. 위치 추정이 시작될 때 몸이 2도 기울어 있었는데, LiDAR 위치 추정은 그때의 몸을 수평으로 여긴다. 그래서 건물 전체가 2도 기울었다.
- **고침 (`level gif with starting pose`):** 출발할 때의 위치와 자세만 정답에 맞췄다. 오른 높이가 2.7 m가 됐다.
- **배운 점:** `check_slam.py`는 출발 자세를 정답에 맞추고 재므로 이 기울기가 점수에 나타나지 않는다. 3D 지도도 같은 이유로 기울 수 있다. 실제 로봇에서는 정답 대신 몸의 기울기를 재는 센서(IMU)로 맞춰야 한다.
