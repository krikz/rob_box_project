cmake_minimum_required(VERSION 3.20)
project(rob_box_nav2_plugins)

# Plugins of the stock Nav2 interfaces, built against the Nav2 of the image (apt), without rebuilding Nav2.
# StuckAgainstProgressChecker replaces docker/main/nav2/controller_stuck_against.patch (#6302).

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(stuck_against_progress_checker SHARED src/stuck_against_progress_checker.cpp)
target_include_directories(stuck_against_progress_checker
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(stuck_against_progress_checker PUBLIC
  geometry_msgs::geometry_msgs
  nav2_core::nav2_core
  nav2_costmap_2d::nav2_costmap_2d_core
  nav2_ros_common::nav2_ros_common
  nav_msgs::nav_msgs
  pluginlib::pluginlib
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

pluginlib_export_plugin_description_file(nav2_core progress_checker_plugins.xml)

install(TARGETS stuck_against_progress_checker
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(stuck_against_progress_checker)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(
  geometry_msgs nav2_core nav2_costmap_2d nav2_ros_common nav_msgs pluginlib rclcpp tf2 tf2_geometry_msgs
)
ament_package()
