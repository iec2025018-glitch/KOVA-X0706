cmake_minimum_required(VERSION 3.10)
project(masqiller_reconfig)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/reconfig_policy.py scripts/lift_arbiter.py scripts/mission_bt.py scripts/rl_skill_runner.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/reconfig_core.py scripts/bt_lite.py scripts/stuck_escape.py scripts/rl_skill_core.py DESTINATION lib/${PROJECT_NAME})
# unit tests (24 Dec, risk suite): offline, no sim. test_rl_obs.py is not here: it needs ~/swerve_metrics/fastsim/rl and the
# masq_rl venv (run it by hand). test_reconfig_core.py is a script (module-level asserts, prints ALL OK): run as a process.
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_stuck_escape test/test_stuck_escape.py)
  ament_add_pytest_test(test_mission_bt_progress test/test_mission_bt_progress.py)
  ament_add_test(test_reconfig_core GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/test_reconfig_core.py)
endif()
ament_package()
