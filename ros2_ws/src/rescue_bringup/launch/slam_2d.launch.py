"""LiDAR 위치 추정 위에서 2D SLAM으로 평면 지도를 만든다.

사용법: ros2 launch rescue_bringup slam_2d.launch.py
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("rescue_bringup"))
    config = str(share / "config" / "slam_2d.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="RViz도 함께 켠다"),

        # RViz를 먼저 켠다. 아래에서 부르는 파일이 rviz 값을 false로 바꾸기 때문이다
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(share / "rviz" / "slam_2d.rviz")],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / "lidar_odometry.launch.py")),
            launch_arguments={"rviz": "false"}.items(),
        ),
        Node(
            package="rescue_bringup",
            executable="cloud_to_scan.py",
            name="cloud_to_scan",
            output="screen",
            parameters=[config],
        ),
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[config],
        ),
    ])
