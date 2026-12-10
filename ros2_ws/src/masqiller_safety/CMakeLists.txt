cmake_minimum_required(VERSION 3.16)
project(masqiller_safety NONE)
find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/safety_supervisor.py scripts/teensy_sim.py scripts/estop_keyboard.py scripts/joy_estop.py
  scripts/field_dashboard.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/safety_core.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_safety_core test/test_safety_core.py)
endif()

ament_package()
