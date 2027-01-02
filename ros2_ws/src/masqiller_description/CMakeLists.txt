cmake_minimum_required(VERSION 3.8)
project(masqiller_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes launch config rviz worlds
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/swerve_driver.py scripts/swerve_odometry.py scripts/corner_leveler.py scripts/stability_guard.py scripts/imu_fusion.py
  scripts/fault_detector.py scripts/tip_model.py
  scripts/width_sensor_core.py scripts/width_sensor_sim.py scripts/width_check.py
  scripts/chassis_feedback_core.py scripts/chassis_supervisor.py scripts/leg_height_sim.py
  scripts/side_drop_core.py scripts/side_drop_guard.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
