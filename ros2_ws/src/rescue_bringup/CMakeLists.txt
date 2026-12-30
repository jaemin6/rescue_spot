cmake_minimum_required(VERSION 3.8)
project(rescue_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/cloud_to_scan.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
