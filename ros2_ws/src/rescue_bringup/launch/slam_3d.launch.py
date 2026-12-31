"""LiDAR 위치 추정 위에서 3D SLAM으로 입체 지도를 만든다.

사용법: ros2 launch rescue_bringup slam_3d.launch.py
IMU가 없는 옛 녹화(floor1, floor2)를 재생할 때는 imu:=false를 붙인다.
지도는 ~/.ros/rescue_slam_3d.db에 저장된다. 실행할 때마다 지우고 새로 만든다.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("rescue_bringup"))
    database = Path.home() / ".ros" / "rescue_slam_3d.db"

    # 위치 추정과 지도 만들기는 IMU를 함께 켜고 함께 끈다. 한쪽만 켜면 위쪽 방향이 서로 달라 지도가 틀어진다
    imu_topic = PythonExpression(["'/imu' if '", LaunchConfiguration("imu"), "' == 'true' else '/unused_imu'"])

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="RViz도 함께 켠다"),
        DeclareLaunchArgument("imu", default_value="true", description="IMU로 지도의 수평을 잡는다"),

        # RViz를 먼저 켠다. 아래에서 부르는 파일이 rviz 값을 false로 바꾸기 때문이다
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(share / "rviz" / "slam_3d.rviz")],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
        # 방금 얼마나 움직였는지 구한다 (2D SLAM과 똑같은 것을 쓴다)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / "lidar_odometry.launch.py")),
            launch_arguments={"rviz": "false", "imu": LaunchConfiguration("imu")}.items(),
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
                ("imu", imu_topic),          # 입력: 몸의 기울기
            ],
        ),
    ])
