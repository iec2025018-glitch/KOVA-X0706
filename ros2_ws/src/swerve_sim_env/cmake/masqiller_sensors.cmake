# masqiller sensor models (sim only).
# Kinematic accelerometer input for the gz IMU sensors (spawn_masqiller.launch.py imu_accel_source:=kinematic):
# loaded from the robot SDF as filename="gz-sim-masq-kinematic-imu-system", installed to lib/ (on
# GZ_SIM_SYSTEM_PLUGIN_PATH, see sim.launch.py / the test harnesses).
add_library(masq_kinematic_imu SHARED src/masqiller/kinematic_imu.cc)
set_target_properties(masq_kinematic_imu PROPERTIES OUTPUT_NAME gz-sim-masq-kinematic-imu-system)
target_compile_features(masq_kinematic_imu PRIVATE cxx_std_17)
target_link_libraries(masq_kinematic_imu PRIVATE gz-sim::gz-sim gz-plugin::register)
install(TARGETS masq_kinematic_imu
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
