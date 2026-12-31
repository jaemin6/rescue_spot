"""LiDAR만으로 Spot의 위치를 추정한다. 시뮬레이터의 정답 위치는 쓰지 않는다.

사용법: ros2 launch rescue_bringup lidar_odometry.launch.py
IMU가 없는 옛 녹화(floor1, floor2)를 재생할 때는 imu:=false를 붙인다. 붙이지 않으면 IMU를 계속 기다린다.
시뮬레이터는 --no-gt-tf를 붙여 실행해야 한다. 정답 TF와 겹치면 위치가 튄다.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("rescue_bringup"))

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="RViz도 함께 켠다"),
        DeclareLaunchArgument("imu", default_value="true", description="출발할 때 IMU로 수평을 잡는다"),
        Node(
            package="rtabmap_odom",
            executable="icp_odometry",
            name="icp_odometry",
            output="screen",
            parameters=[
                str(share / "config" / "lidar_odometry.yaml"),
                # 첫 IMU 값으로 몸의 기울기를 알아낸 뒤 시작한다. 그래야 지도의 바닥이 수평이 된다
                {"wait_imu_to_init": ParameterValue(LaunchConfiguration("imu"), value_type=bool)},
            ],
            remappings=[
                ("scan_cloud", "/points"),   # 입력: LiDAR 점
                ("scan", "/unused_scan"),    # 2D 스캔은 받지 않는다. 2D SLAM의 /scan과 겹치지 않게 한다
                ("imu", "/imu"),             # 입력: 몸의 기울기
                ("odom", "/lidar/odom"),     # 출력: 추정한 위치
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(share / "rviz" / "spot_lidar.rviz")],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
