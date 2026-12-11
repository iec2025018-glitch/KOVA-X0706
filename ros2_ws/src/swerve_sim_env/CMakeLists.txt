cmake_minimum_required(VERSION 3.22)
project(swerve_sim_env)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)

# Gazebo system plugins are installed to lib/ and found through GZ_SIM_SYSTEM_PLUGIN_PATH
# (sim.launch.py sets it).

# ---- Suite A: yosemite_real -------------------------------------------------------
include(cmake/yosemite_real.cmake)

# ---- Suite B: roboterrain ---------------------------------------------------------
include(cmake/roboterrain.cmake)

# ---- masqiller sensor models (gz system plugins) ------------------------------------
include(cmake/masqiller_sensors.cmake)

# ---- shared -----------------------------------------------------------------------
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config/masqiller_models DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY config/dds DESTINATION share/${PROJECT_NAME}/config)   # Fast DDS large-data profile (launch/masq_dds.py)
install(DIRECTORY worlds/validation DESTINATION share/${PROJECT_NAME}/worlds)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
