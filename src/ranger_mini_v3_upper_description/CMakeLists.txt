cmake_minimum_required(VERSION 3.8)
project(ranger_mini_v3_upper_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY launch meshes rviz urdf DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_package()

