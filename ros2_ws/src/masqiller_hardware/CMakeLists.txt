cmake_minimum_required(VERSION 3.16)
project(masqiller_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# wire protocol + transports (no ROS dependency, shared with the unit test)
add_library(masqiller_link STATIC src/protocol.cpp src/transport.cpp)
target_include_directories(masqiller_link PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
set_target_properties(masqiller_link PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(masqiller_hardware SHARED src/masqiller_system.cpp)
target_include_directories(masqiller_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(masqiller_hardware PUBLIC
  masqiller_link
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS})
pluginlib_export_plugin_description_file(hardware_interface masqiller_hardware.xml)

# sensor frame_id / topic relay (RealSense -> sim topic names and URDF frames)
add_executable(frame_relay src/frame_relay.cpp)
target_link_libraries(frame_relay rclcpp::rclcpp ${sensor_msgs_TARGETS})

install(TARGETS masqiller_hardware masqiller_link EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS frame_relay DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
# battery alarm (opt-in: nothing starts it automatically)
install(PROGRAMS scripts/battery_watch.py scripts/battery_watch_core.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY urdf firmware DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol masqiller_link)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle std_msgs sensor_msgs diagnostic_msgs)
ament_package()
