cmake_minimum_required(VERSION 3.8)
project(ranger_mapping_test_scene)
find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/prepare_scene scripts/start_scene DESTINATION lib/${PROJECT_NAME})

# Group assets by scene in the source tree, but preserve the ROS share layout.
set(scenes "${CMAKE_CURRENT_SOURCE_DIR}/../../scenes")
foreach(scene IN ITEMS floor1 floor16 loop_corridor)
  install(FILES "${scenes}/${scene}/${scene}.sdf" DESTINATION share/${PROJECT_NAME}/worlds)
  install(FILES "${scenes}/${scene}/${scene}_gui.config" DESTINATION share/${PROJECT_NAME}/config)
endforeach()
install(FILES
  "${scenes}/floor1/lobby.obj"
  "${scenes}/floor1/lobby.mtl"
  "${scenes}/floor1/lobby.png"
  DESTINATION share/${PROJECT_NAME}/worlds/floor1)
install(FILES
  "${scenes}/floor16/corridor.obj"
  "${scenes}/floor16/corridor.mtl"
  "${scenes}/floor16/interior.png"
  DESTINATION share/${PROJECT_NAME}/worlds/floor16)
ament_package()
