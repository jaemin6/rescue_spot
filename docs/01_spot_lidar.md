# 1단계: Spot + 3D LiDAR → RViz

## 실행 (터미널 3개)

```bash
# 1) 시뮬레이션. 처음에는 자동 보행(--demo)으로 확인
~/rescue_spot/isaac/scripts/run_spot_lidar.sh --demo

# 2) RViz
source /opt/ros/humble/setup.bash
rviz2 -d ~/rescue_spot/ros2_ws/src/rescue_bringup/rviz/spot_lidar.rviz --ros-args -p use_sim_time:=true

# 3) 확인
source /opt/ros/humble/setup.bash
ros2 topic list
ros2 topic hz /points
ros2 run tf2_ros tf2_echo odom lidar_link
```

직접 조종하려면 `--demo`를 빼고 실행한 뒤:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.6 -p turn:=0.6
```

## 구성

| 항목 | 값 |
|---|---|
| LiDAR | Ouster OS1, 32채널, 20Hz, 수직 ±22.5° |
| 토픽 | `/points`, `/imu`, `/ground_truth/odom`, `/tf`, `/clock`, `/cmd_vel` |
| TF | `odom → base_link → lidar_link` |

- `/ground_truth/odom`과 `odom → base_link` TF는 시뮬레이터의 **정답 위치**다. SLAM이 이 TF를 발행할 때는 `--no-gt-tf`로 끄고, 정답은 오차 비교에만 쓴다.
- LiDAR(20Hz)와 렌더링(20Hz)을 맞춘 이유: 4.5.0은 LiDAR가 렌더링보다 느리면 이전 프레임의 점이 남아 번질 수 있다 ([NVIDIA 포럼](https://forums.developer.nvidia.com/t/unwanted-lidar-point-smearing-in-isaac-sim-4-5-0/326386)).
- 주기는 시뮬레이션 시간 기준이라, 컴퓨터가 느리면 `ros2 topic hz`는 20보다 낮게 나온다.

## 확인할 것

- [ ] Spot이 넘어지지 않고 걷는다
- [ ] RViz에서 벽과 선반이 보인다
- [ ] Spot이 돌 때 벽이 번지거나 두 겹이 되지 않는다
