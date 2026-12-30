# 2단계: 무너진 2층 건물 맵

![미리보기](images/collapsed_building.png)

왼쪽 위부터 바깥 모습, 1층, 2층, 실행 화면이다. 앞의 세 장은 구조가 보이도록 밝게 찍었고, 실제로는 마지막 사진처럼 어둡고 먼지가 끼어 있다.

## 실행

```bash
cd ~/rescue_spot/isaac/scripts

# 1층 자동 탐색 (입구에서 시작해 한 바퀴 돌고 입구로 돌아옴)
./run_spot_lidar.sh --env collapsed --demo --follow-cam

# 직접 조종 (/cmd_vel)
./run_spot_lidar.sh --env collapsed --follow-cam

# 2층에서 바로 시작
./run_spot_lidar.sh --env collapsed --demo floor2 --follow-cam

# 실험: 무너진 바닥판을 타고 2층으로 올라가기
./run_spot_lidar.sh --env collapsed --demo ramp --follow-cam
```

먼지 효과를 끄려면 `--no-dust`를 붙인다. 먼지는 화면에만 보이고 LiDAR 점에는 나타나지 않는다.

`--follow-cam`을 빼면 화면을 마우스로 자유롭게 움직일 수 있다. RViz는 1단계와 같다.

## 건물

18 x 12 m, 2층 바닥 높이 2.8 m. 원점은 입구 앞 4 m이고 +x가 건물 안쪽이다.

| 위층으로 가는 길 | 크기 | 용도 |
|---|---|---|
| 무너진 바닥판 | 경사 약 15도, 폭 약 2.4 m | 기본 보행 정책으로 올라가 볼 후보 |
| 계단 | 16단, 한 단 17.5 cm, 폭 1.8 m | 계단용 보행 정책을 학습한 뒤 사용 |

기본 Spot 정책은 평지용이라 두 길 모두 성공이 보장되지 않는다.

1층의 무너진 곳:

| 무엇 | 위치 |
|---|---|
| 기울어진 기둥 2개, 부러진 기둥 1개 | y=-1.5 줄, x 10, 14, 18.6 |
| 무너져 내린 2층 바닥: 구멍, 바닥 조각, 쏟아진 가구와 잔해 | 복도 동쪽 끝, x 18.7~22.0, y -1.4~1.4 |
| 벽의 구멍 | y=1.5 벽, x 11.5~13.0 |
| 윗부분이 무너진 벽 | x=14 벽, y 3.0~4.2 |

벽의 구멍 위치를 바꾸면 가스 계산에 쓰는 `hazard_model.py`의 `is_wall()`도 같이 바꾼다.

## 요구조자 정답

| 이름 | 위치 | 좌표 (x, y) |
|---|---|---|
| V1 | 1층 북동쪽 방 | 19.8, 4.4 |
| V2 | 1층, 무너진 바닥판 아래 | 14.6, -4.6 |
| V3 | 2층 북동쪽 방, 계단 위에서 걸어서 약 6 m | 19.8, 4.4 |
| V4 | 2층 서쪽 방 | 5.6, 4.2 |

V1과 V3은 평면 좌표가 같고 층만 다르다. 2D 지도에서는 같은 점이 되므로 3D 지도가 필요한 이유를 보여준다.

정답 좌표, 시작 위치, 경로는 `isaac/worlds/collapsed_building.json`에 있다. 탐지 결과를 채점할 때만 쓰고 탐색에는 쓰지 않는다. `--demo`도 시뮬레이터의 정답 위치로 걷는 시험용 기능이다.

`odom`의 원점은 Spot의 시작 위치다. 정답과 비교할 때는 시작 위치(`starts`)만큼 더해야 한다.

## 맵 바꾸기

`isaac/scripts/build_collapsed_building.py`의 값을 고친 뒤 실행한다. `--seed`를 바꾸면 잔해 배치만 달라진다. 배치를 바꾸면 통로가 막히지 않았는지 화면으로 확인한다.

```bash
~/isaac-sim/python.sh ~/rescue_spot/isaac/scripts/build_collapsed_building.py --seed 8
```
