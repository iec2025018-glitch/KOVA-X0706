# Suite B: roboterrain. Owned by the RoboTerrain port; nothing here touches yosemite_real.
install(DIRECTORY worlds/roboterrain DESTINATION share/${PROJECT_NAME}/worlds)
install(DIRECTORY models/roboterrain DESTINATION share/${PROJECT_NAME}/models)
install(DIRECTORY config/roboterrain DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY media/roboterrain DESTINATION share/${PROJECT_NAME}/media)
install(DIRECTORY third_party/roboterrain DESTINATION share/${PROJECT_NAME}/third_party)
install(FILES README_roboterrain.md DESTINATION share/${PROJECT_NAME})

# Actor pose publisher (port of RoboTerrain actor_publisher), a gz-sim 10 system.
# Loaded from SDF as filename="gz-sim-rt-actor-pose-publisher-system"; installed to
# lib/, which the launch file puts on GZ_SIM_SYSTEM_PLUGIN_PATH.
add_library(rt_actor_pose_publisher SHARED src/roboterrain/actor_pose_publisher.cc)
set_target_properties(rt_actor_pose_publisher PROPERTIES
  OUTPUT_NAME gz-sim-rt-actor-pose-publisher-system)
target_compile_features(rt_actor_pose_publisher PRIVATE cxx_std_17)
target_link_libraries(rt_actor_pose_publisher PRIVATE
  gz-sim::gz-sim
  gz-plugin::register)
install(TARGETS rt_actor_pose_publisher
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

# Python nodes / helpers
install(PROGRAMS
  scripts/roboterrain/rt_metrics_collector.py
  scripts/roboterrain/mimic_follower.py
  scripts/roboterrain/lift_actuator.py
  scripts/roboterrain/lift_dc.py
  scripts/roboterrain/imu_complementary.py
  scripts/roboterrain/imu_cov_fill.py
  scripts/roboterrain/motor_model.py
  scripts/roboterrain/fault_injector.py
  scripts/roboterrain/stepper_model.py
  scripts/roboterrain/stepper_axis.py
  scripts/roboterrain/tof_cone_min.py
  scripts/roboterrain/depth_noise.py
  scripts/roboterrain/sensor_delay.py
  scripts/roboterrain/terramechanics.py
  scripts/roboterrain/soil_contact.py
  scripts/roboterrain/teensy_emulator.py
  scripts/roboterrain/timing_relay.py
  DESTINATION lib/${PROJECT_NAME})
