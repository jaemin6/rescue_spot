#!/usr/bin/env bash
# Spot이 정해진 경로를 한 번 걷는 동안 LiDAR와 IMU 데이터를 녹화한다 (rosbag).
# 같은 녹화를 2D SLAM과 3D SLAM에 똑같이 넣어 비교하는 데 쓴다.
# 사용법: ./record_walk.sh [floor1|floor2|upstairs|victims]     저장: data/bags/<경로>
ROUTE="${1:-floor1}"
POLICY=flat
[[ "$ROUTE" = upstairs || "$ROUTE" = victims ]] && POLICY=stairs   # 계단을 오르는 경로는 계단 정책으로 걷는다
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAG="$HERE/../../data/bags/$ROUTE"
LOG="$(mktemp)"

if [ -e "$BAG" ]; then
  echo "이미 녹화가 있습니다: $(realpath "$BAG")  다시 녹화하려면 지우거나 이름을 바꾸세요." >&2
  exit 1
fi
mkdir -p "$(dirname "$BAG")"
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

set -m   # 프로그램마다 따로 종료 신호를 보낼 수 있게 한다
ros2 bag record -o "$BAG" /clock /points /imu /tf /ground_truth/odom </dev/null &
RECORD=$!
"$HERE/run_spot_lidar.sh" --env collapsed --headless --no-gt-tf --demo "$ROUTE" --policy "$POLICY" >"$LOG" 2>&1 </dev/null &
SIM=$!
trap 'kill -INT -- -$SIM -$RECORD 2>/dev/null' INT TERM

# 경로를 다 걷거나, 넘어지거나, 시뮬레이터가 꺼질 때까지 기다린다
while kill -0 $SIM 2>/dev/null && ! grep -qE "경로 '$ROUTE' 완료|넘어졌습니다" "$LOG"; do sleep 0.5; done
grep "^\[rescue_spot\]" "$LOG"
grep -q "경로 '$ROUTE' 완료" "$LOG"
DONE=$?

# 녹화를 먼저 끝내야 파일이 온전하게 저장된다
kill -INT -- -$RECORD 2>/dev/null
wait $RECORD
kill -INT -- -$SIM 2>/dev/null
for _ in $(seq 20); do kill -0 $SIM 2>/dev/null || break; sleep 0.5; done
kill -KILL -- -$SIM 2>/dev/null

if [ $DONE -ne 0 ]; then
  echo "경로를 끝까지 걷지 못했습니다. 로그: $LOG" >&2
  exit 1
fi
rm -f "$LOG"
ros2 bag info "$BAG"
