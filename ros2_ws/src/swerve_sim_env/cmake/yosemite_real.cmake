# Suite A: yosemite_real. Nothing here touches roboterrain.
install(DIRECTORY worlds/yosemite_real DESTINATION share/${PROJECT_NAME}/worlds)
# models/yosemite_real is not in git (1.6 GB; fetch_assets.sh yosemite): a clean checkout must still build.
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/models/yosemite_real)
  install(DIRECTORY models/yosemite_real DESTINATION share/${PROJECT_NAME}/models)
else()
  message(WARNING "models/yosemite_real missing: Yosemite worlds need ./fetch_assets.sh yosemite")
endif()
install(DIRECTORY config/yosemite_real DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY media/yosemite_real DESTINATION share/${PROJECT_NAME}/media)

# TerrainZones: per-wheel soft-soil forces + surface ground truth (gz-sim 10 system).
# Loaded from SDF as filename="swerve-terrain-zones-system"; installed to lib/, which the
# launch file puts on GZ_SIM_SYSTEM_PLUGIN_PATH.
add_library(yosemite_terrain_zones SHARED src/yosemite_real/terrain_zones.cc)
set_target_properties(yosemite_terrain_zones PROPERTIES OUTPUT_NAME swerve-terrain-zones-system)
target_compile_features(yosemite_terrain_zones PRIVATE cxx_std_17)
target_link_libraries(yosemite_terrain_zones PRIVATE gz-sim::gz-sim gz-plugin::register)
install(TARGETS yosemite_terrain_zones LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)

install(PROGRAMS
  scripts/yosemite_real/fetch_yosemite_terrain.py
  scripts/yosemite_real/yosemite_drive_test.py
  scripts/yosemite_real/test_yosemite.sh
  scripts/yosemite_real/addon_effects.py
  scripts/yosemite_real/capture_effects.py
  scripts/yosemite_real/assess_yosemite.py
  scripts/yosemite_real/render_yosemite.py
  DESTINATION lib/${PROJECT_NAME})
