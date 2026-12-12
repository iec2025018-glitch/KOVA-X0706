cmake_minimum_required(VERSION 3.10)
project(masqiller_slope_critic)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
set(deps nav2_mppi_controller nav2_costmap_2d nav2_ros_common pluginlib rclcpp sensor_msgs geometry_msgs tf2 tf2_ros)

# pure model (no ROS): unit-tested
add_library(${PROJECT_NAME}_model SHARED src/slope_model.cpp src/stall_memory.cpp)
target_include_directories(${PROJECT_NAME}_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_model PUBLIC Eigen3::Eigen)
target_compile_options(${PROJECT_NAME}_model PRIVATE -O3)

# MPPI critic plugin (mppi::critics::MasqillerSlopeCritic)
add_library(${PROJECT_NAME} SHARED src/slope_critic.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${PROJECT_NAME}_model nav2_mppi_controller::mppi_controller nav2_costmap_2d::nav2_costmap_2d_core
  nav2_ros_common::nav2_ros_common pluginlib::pluginlib rclcpp::rclcpp tf2::tf2 tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS})
pluginlib_export_plugin_description_file(nav2_mppi_controller critics.xml)

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_model ARCHIVE DESTINATION lib LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/)
install(FILES critics.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_slope_model test/test_slope_model.cpp)
    target_link_libraries(test_slope_model ${PROJECT_NAME}_model)
    ament_add_gtest(test_stall_memory test/test_stall_memory.cpp)
    target_link_libraries(test_stall_memory ${PROJECT_NAME}_model)
    # plugin integration test: built, run by hand with the install space sourced (see the file header)
    ament_add_gtest_executable(test_slope_critic_plugin test/test_slope_critic_plugin.cpp
      SKIP_LINKING_MAIN_LIBRARIES)
    target_link_libraries(test_slope_critic_plugin nav2_mppi_controller::mppi_controller
      nav2_costmap_2d::nav2_costmap_2d_core pluginlib::pluginlib rclcpp::rclcpp ${sensor_msgs_TARGETS})
  endif()
endif()
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME} ${PROJECT_NAME}_model)
ament_export_dependencies(${deps} Eigen3)
ament_package()
