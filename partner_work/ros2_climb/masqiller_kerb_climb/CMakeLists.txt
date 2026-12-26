cmake_minimum_required(VERSION 3.10)
project(masqiller_kerb_climb NONE)   # Python only, no compiler needed
find_package(ament_cmake REQUIRED)
# climb_core.py and params.json stay in partner_work/sensor_climb (one copy for all simulators); they are installed next to the node
set(CLIMB_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../sensor_climb" CACHE PATH "folder with climb_core.py and params.json")
install(PROGRAMS scripts/kerb_climb_node.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/climb_bridge.py ${CLIMB_CORE_DIR}/climb_core.py ${CLIMB_CORE_DIR}/params.json DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
