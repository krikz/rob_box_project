cmake_minimum_required(VERSION 3.8)
project(rob_box_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED)
# Guests take operator commands over Gazebo transport (recess.cpp, kGuestTopic).
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
add_library(rob_box_recess SHARED src/recess.cpp)
target_compile_features(rob_box_recess PRIVATE cxx_std_17)
target_link_libraries(rob_box_recess PRIVATE
  gz-sim::gz-sim gz-plugin::register gz-transport::core gz-msgs::core
)
# The coach scene: people doing squats in front of the robot (rob_box_sim.trainer).
add_library(rob_box_trainer SHARED src/trainer.cpp)
target_compile_features(rob_box_trainer PRIVATE cxx_std_17)
target_link_libraries(rob_box_trainer PRIVATE
  gz-sim::gz-sim gz-plugin::register gz-transport::core gz-msgs::core
)
# The choreographer scene: a group dances in front of the robot (rob_box_sim.dancers).
add_library(rob_box_dancers SHARED src/dancers.cpp)
target_compile_features(rob_box_dancers PRIVATE cxx_std_17)
target_link_libraries(rob_box_dancers PRIVATE
  gz-sim::gz-sim gz-plugin::register gz-transport::core gz-msgs::core
)
install(TARGETS rob_box_recess rob_box_trainer rob_box_dancers LIBRARY DESTINATION lib)
# Let the Gazebo server find the library after sourcing the workspace.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/recess.dsv.in")

# Модули без ROS (миры, геометрия) — python-пакет rob_box_sim.
ament_python_install_package(${PROJECT_NAME})

# worlds/local/ — миры из карты робота, в git и в образ не идут (карта дома).
install(
  DIRECTORY config launch scenarios worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "local" EXCLUDE
)

ament_package()
