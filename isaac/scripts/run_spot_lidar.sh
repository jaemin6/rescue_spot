#!/usr/bin/env bash
# 사용법: ./run_spot_lidar.sh [--env collapsed] [--demo] [--follow-cam] ...
# Isaac Sim 위치가 다르면: ISAAC_SIM=/경로 ./run_spot_lidar.sh
ISAAC_SIM="${ISAAC_SIM:-$HOME/isaac-sim}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ ! -x "$ISAAC_SIM/python.sh" ]; then
  echo "Isaac Sim을 찾지 못했습니다: $ISAAC_SIM/python.sh" >&2
  exit 1
fi

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  # 시스템에 Humble이 없으면 Isaac Sim에 들어 있는 ROS 2 라이브러리를 쓴다.
  export ROS_DISTRO=humble
  export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$ISAAC_SIM/exts/isaacsim.ros2.bridge/humble/lib"
fi

exec "$ISAAC_SIM/python.sh" "$HERE/spot_lidar_ros2.py" "$@"
