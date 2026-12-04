cmake_minimum_required(VERSION 3.0.2)
project(sim_collab)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  trajectory_msgs
  gazebo_msgs
  message_generation
  tf2
  tf2_ros
  actionlib
  move_base_msgs
  nav_core
  pluginlib
  base_local_planner
)

add_service_files(FILES DetectWarehouse.srv)
generate_messages(DEPENDENCIES geometry_msgs)

catkin_package(LIBRARIES collab_local_planner CATKIN_DEPENDS geometry_msgs message_runtime)

include_directories(${catkin_INCLUDE_DIRS})

add_library(collab_local_planner src/collab_local_planner.cpp)
target_link_libraries(collab_local_planner ${catkin_LIBRARIES})
add_dependencies(collab_local_planner ${catkin_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  add_executable(checked_lateral_turn_test test/checked_lateral_turn_test.cpp)
  add_test(NAME sim_collab_checked_lateral_turn COMMAND checked_lateral_turn_test)
  add_executable(parking_turn_clearance_test test/parking_turn_clearance_test.cpp)
  add_test(NAME sim_collab_parking_turn_clearance COMMAND parking_turn_clearance_test)
endif()

install(TARGETS collab_local_planner LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(FILES local_planner_plugin.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

# C++ 版协同节点（A*、路径跟踪、机械臂/夹爪控制全在 C++ 里）
add_executable(sim_collab_node src/sim_collab_node.cpp)
target_link_libraries(sim_collab_node ${catkin_LIBRARIES})
add_dependencies(sim_collab_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# C++ 版真值定位（map->odom）
add_executable(ground_truth_tf src/ground_truth_tf.cpp)
target_link_libraries(ground_truth_tf ${catkin_LIBRARIES})
add_dependencies(ground_truth_tf ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

install(TARGETS sim_collab_node ground_truth_tf
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config cartographer rviz maps urdf
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/sim_collab_node.py
  scripts/fake_ready_pub.py
  scripts/ground_truth_tf.py
  scripts/voice_dispatch.py
  scripts/asr_selftest.py
  scripts/warehouse_ocr.py
  scripts/nav_scan.py
  scripts/pickup_vision.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS scripts/voice_demo.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(FILES scripts/voice_rules.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY scripts/asr
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  FILES_MATCHING PATTERN "*.py"
)
