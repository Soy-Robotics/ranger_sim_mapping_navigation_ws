cmake_minimum_required(VERSION 3.8)
project(soyai_description)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch meshes urdf viz DESTINATION share/${PROJECT_NAME})
# A standalone RViz model checkout does not need the Gazebo test stand.
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../scenes/stand/stand.sdf"
  DESTINATION share/${PROJECT_NAME}/worlds OPTIONAL)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
# Leave large STEP files in the source package unless a CAD install is requested.
option(INSTALL_SOYAI_CAD "Install the STEP files" OFF)
if(INSTALL_SOYAI_CAD)
  install(DIRECTORY stp DESTINATION share/${PROJECT_NAME})
endif()
ament_package()
