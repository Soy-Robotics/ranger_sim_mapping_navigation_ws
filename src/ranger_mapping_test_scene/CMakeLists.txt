cmake_minimum_required(VERSION 3.8)
project(ranger_mapping_test_scene)
find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/prepare_scene scripts/start_scene DESTINATION lib/${PROJECT_NAME})

# Group assets by scene in the source tree, but preserve the ROS share layout.
set(scenes "${CMAKE_CURRENT_SOURCE_DIR}/../../scenes")
foreach(scene IN ITEMS floor16 high_speed_corridor loop_corridor mapping_test)
  install(FILES "${scenes}/${scene}/${scene}.sdf" DESTINATION share/${PROJECT_NAME}/worlds)
endforeach()
install(FILES
  "${scenes}/floor16/floor16_gui.config"
  "${scenes}/high_speed_corridor/high_speed_gui.config"
  "${scenes}/loop_corridor/loop_corridor_gui.config"
  "${scenes}/mapping_test/gui.config"
  DESTINATION share/${PROJECT_NAME}/config)
install(FILES
  "${scenes}/floor16/corridor.obj"
  "${scenes}/floor16/corridor.mtl"
  "${scenes}/floor16/interior.png"
  DESTINATION share/${PROJECT_NAME}/worlds/floor16)
ament_package()
