cmake_minimum_required(VERSION 3.10)
project(masqiller_navigation)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/cloud_to_scan.py scripts/tof_to_cloud.py scripts/lifecycle_activate.py
  scripts/elevation_mapper.py scripts/footprint_publisher.py
  scripts/narrow_gap.py scripts/far_goal.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/vegetation_layer.py DESTINATION lib/${PROJECT_NAME})   # imported by elevation_mapper.py
ament_package()
