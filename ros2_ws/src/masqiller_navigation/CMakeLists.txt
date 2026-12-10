cmake_minimum_required(VERSION 3.10)
project(masqiller_navigation)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/cloud_to_scan.py scripts/tof_to_cloud.py scripts/lifecycle_activate.py
  scripts/elevation_mapper.py scripts/footprint_publisher.py DESTINATION lib/${PROJECT_NAME})
ament_package()
