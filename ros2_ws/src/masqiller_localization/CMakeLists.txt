cmake_minimum_required(VERSION 3.10)
project(masqiller_localization)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/slip_odometry.py scripts/lidar_odometry.py scripts/visual_odometry.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
