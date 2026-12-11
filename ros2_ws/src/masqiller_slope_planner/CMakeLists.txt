cmake_minimum_required(VERSION 3.10)
project(masqiller_slope_planner)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)
set(deps geometry_msgs nav2_core nav2_costmap_2d nav2_ros_common nav_msgs pluginlib rclcpp sensor_msgs tf2 tf2_ros)

# pure search (no ROS): unit-tested
add_library(${PROJECT_NAME}_core SHARED src/lattice_planner.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_core PUBLIC Threads::Threads)
target_compile_options(${PROJECT_NAME}_core PRIVATE -O3)

# Nav2 global planner plugin (masqiller_slope_planner::SlopeLatticePlanner)
add_library(${PROJECT_NAME} SHARED src/slope_planner.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${PROJECT_NAME}_core nav2_core::nav2_core nav2_costmap_2d::nav2_costmap_2d_core nav2_ros_common::nav2_ros_common
  pluginlib::pluginlib rclcpp::rclcpp tf2::tf2 tf2_ros::tf2_ros ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS})
pluginlib_export_plugin_description_file(nav2_core global_planner_plugin.xml)

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/)
install(FILES global_planner_plugin.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_lattice_planner test/test_lattice_planner.cpp TIMEOUT 120)
    target_link_libraries(test_lattice_planner ${PROJECT_NAME}_core)
    target_compile_options(test_lattice_planner PRIVATE -O2)
    # plugin integration test: built, run by hand with the install space sourced (see the file header)
    ament_add_gtest_executable(test_slope_planner_plugin test/test_slope_planner_plugin.cpp
      SKIP_LINKING_MAIN_LIBRARIES)
    target_link_libraries(test_slope_planner_plugin nav2_core::nav2_core nav2_costmap_2d::nav2_costmap_2d_core
      pluginlib::pluginlib rclcpp::rclcpp tf2::tf2 ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS})
  endif()
endif()
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME} ${PROJECT_NAME}_core)
ament_export_dependencies(${deps})
ament_package()
