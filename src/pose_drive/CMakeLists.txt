cmake_minimum_required(VERSION 3.0.2)
project(pose_drive)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
)

find_package(gazebo REQUIRED)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
)

catkin_package()

add_library(pose_drive_plugin src/pose_drive_plugin.cpp)
target_link_libraries(pose_drive_plugin
  ${catkin_LIBRARIES}
  ${GAZEBO_LIBRARIES}
)
add_dependencies(pose_drive_plugin ${catkin_EXPORTED_TARGETS})
