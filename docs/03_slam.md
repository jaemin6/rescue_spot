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

## 4. 2D와 3D 비교 (예정)

같은 경로, 같은 위치 추정으로 지도만 다르게 만든다.

| 비교할 것 | 재는 방법 |
|---|---|
| 위치 오차 | `/ground_truth/odom`과 비교 |
| V1과 V3 구분 | 평면 좌표가 같고 높이만 다른 두 사람이 지도에서 나뉘는지 |
| 내려앉은 바닥 | 지도에 바닥의 높이가 남는지 |
| 계산량 | CPU, 메모리, 지도 파일 크기 |
