cmake_minimum_required(VERSION 3.8)
project(pva_tracker)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(
  tracker_sim_auto_arm_takeoff
  src/tracker_sim_auto_arm_takeoff.cpp
)

ament_target_dependencies(
  tracker_sim_auto_arm_takeoff
  rclcpp
  trajectory_msgs
  geometry_msgs
  mavros_msgs
  nav_msgs
)

target_link_libraries(
  tracker_sim_auto_arm_takeoff
  Eigen3::Eigen
)

install(
  TARGETS tracker_sim_auto_arm_takeoff
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
