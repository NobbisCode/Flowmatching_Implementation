cmake_minimum_required(VERSION 3.16)
project(fm_rviz_tools)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)
add_library(fm_rviz_tools SHARED
  src/go_stop_tool.cpp src/go_stop_tool.hpp src/map_reset_tool.cpp src/map_reset_tool.hpp)
target_compile_features(fm_rviz_tools PUBLIC cxx_std_17)
target_link_libraries(fm_rviz_tools
  pluginlib::pluginlib rclcpp::rclcpp rviz_common::rviz_common ${std_msgs_TARGETS} Qt6::Widgets)

pluginlib_export_plugin_description_file(rviz_common plugins.xml)
install(TARGETS fm_rviz_tools LIBRARY DESTINATION lib)
ament_package()
