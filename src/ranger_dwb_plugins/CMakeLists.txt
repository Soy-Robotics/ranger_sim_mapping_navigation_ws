cmake_minimum_required(VERSION 3.8)
project(ranger_dwb_plugins)

find_package(ament_cmake REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_plugins REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(pluginlib REQUIRED)

add_library(ranger_dwb_plugins SHARED src/ranger_trajectory_generator.cpp src/ranger_motion_critic.cpp)
target_compile_features(ranger_dwb_plugins PUBLIC cxx_std_17)
ament_target_dependencies(ranger_dwb_plugins dwb_core dwb_plugins nav_2d_msgs pluginlib)
pluginlib_export_plugin_description_file(dwb_core plugins.xml)
install(TARGETS ranger_dwb_plugins LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  ament_add_gtest(trajectory_generator_test test/trajectory_generator_test.cpp)
  ament_target_dependencies(trajectory_generator_test dwb_core dwb_plugins nav_2d_msgs
                            pluginlib rclcpp rclcpp_lifecycle)
endif()

ament_package()
