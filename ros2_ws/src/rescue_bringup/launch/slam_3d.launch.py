"""LiDAR 위치 추정 위에서 3D SLAM으로 입체 지도를 만든다.

사용법: ros2 launch rescue_bringup slam_3d.launch.py
지도는 ~/.ros/rescue_slam_3d.db에 저장된다. 실행할 때마다 지우고 새로 만든다.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("rescue_bringup"))
    database = Path.home() / ".ros" / "rescue_slam_3d.db"

    return LaunchDescription([
        # 방금 얼마나 움직였는지 구한다 (2D SLAM과 똑같은 것을 쓴다)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / "lidar_odometry.launch.py")),
            launch_arguments={"rviz": "false"}.items(),
        ),
        # 지나온 자리를 기억하고 전체 지도에서의 위치를 구한다
        Node(
            package="rtabmap_slam",
            executable="rtabmap",
            name="rtabmap",
            output="screen",
            arguments=["-d"],   # 이전 지도를 지우고 시작한다
            parameters=[
                str(share / "config" / "slam_3d.yaml"),
                {"database_path": str(database)},
            ],
            remappings=[
                ("scan_cloud", "/points"),   # 입력: LiDAR 점
                ("odom", "/lidar/odom"),     # 입력: 추정한 위치
            ],
        ),
    ])
