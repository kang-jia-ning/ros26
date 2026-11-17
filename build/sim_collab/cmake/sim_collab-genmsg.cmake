# generated from genmsg/cmake/pkg-genmsg.cmake.em

message(STATUS "sim_collab: 0 messages, 1 services")

set(MSG_I_FLAGS "-Igeometry_msgs:/opt/ros/noetic/share/geometry_msgs/cmake/../msg;-Istd_msgs:/opt/ros/noetic/share/std_msgs/cmake/../msg")

# Find all generators
find_package(gencpp REQUIRED)
find_package(geneus REQUIRED)
find_package(genlisp REQUIRED)
find_package(gennodejs REQUIRED)
find_package(genpy REQUIRED)

add_custom_target(sim_collab_generate_messages ALL)

# verify that message/service dependencies have not changed since configure



get_filename_component(_filename "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv" NAME_WE)
add_custom_target(_sim_collab_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "sim_collab" "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv" "geometry_msgs/PoseStamped:geometry_msgs/Point:std_msgs/Header:geometry_msgs/Pose:geometry_msgs/Quaternion"
)

#
#  langs = gencpp;geneus;genlisp;gennodejs;genpy
#

### Section generating for lang: gencpp
### Generating Messages

### Generating Services
_generate_srv_cpp(sim_collab
  "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/sim_collab
)

### Generating Module File
_generate_module_cpp(sim_collab
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/sim_collab
  "${ALL_GEN_OUTPUT_FILES_cpp}"
)

add_custom_target(sim_collab_generate_messages_cpp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_cpp}
)
add_dependencies(sim_collab_generate_messages sim_collab_generate_messages_cpp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv" NAME_WE)
add_dependencies(sim_collab_generate_messages_cpp _sim_collab_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(sim_collab_gencpp)
add_dependencies(sim_collab_gencpp sim_collab_generate_messages_cpp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS sim_collab_generate_messages_cpp)

### Section generating for lang: geneus
### Generating Messages

### Generating Services
_generate_srv_eus(sim_collab
  "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/sim_collab
)

### Generating Module File
_generate_module_eus(sim_collab
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/sim_collab
  "${ALL_GEN_OUTPUT_FILES_eus}"
)

add_custom_target(sim_collab_generate_messages_eus
  DEPENDS ${ALL_GEN_OUTPUT_FILES_eus}
)
add_dependencies(sim_collab_generate_messages sim_collab_generate_messages_eus)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv" NAME_WE)
add_dependencies(sim_collab_generate_messages_eus _sim_collab_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(sim_collab_geneus)
add_dependencies(sim_collab_geneus sim_collab_generate_messages_eus)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS sim_collab_generate_messages_eus)

### Section generating for lang: genlisp
### Generating Messages

### Generating Services
_generate_srv_lisp(sim_collab
  "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/sim_collab
)

### Generating Module File
_generate_module_lisp(sim_collab
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/sim_collab
  "${ALL_GEN_OUTPUT_FILES_lisp}"
)

add_custom_target(sim_collab_generate_messages_lisp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_lisp}
)
add_dependencies(sim_collab_generate_messages sim_collab_generate_messages_lisp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv" NAME_WE)
add_dependencies(sim_collab_generate_messages_lisp _sim_collab_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(sim_collab_genlisp)
add_dependencies(sim_collab_genlisp sim_collab_generate_messages_lisp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS sim_collab_generate_messages_lisp)

### Section generating for lang: gennodejs
### Generating Messages

### Generating Services
_generate_srv_nodejs(sim_collab
  "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/sim_collab
)

### Generating Module File
_generate_module_nodejs(sim_collab
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/sim_collab
  "${ALL_GEN_OUTPUT_FILES_nodejs}"
)

add_custom_target(sim_collab_generate_messages_nodejs
  DEPENDS ${ALL_GEN_OUTPUT_FILES_nodejs}
)
add_dependencies(sim_collab_generate_messages sim_collab_generate_messages_nodejs)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv" NAME_WE)
add_dependencies(sim_collab_generate_messages_nodejs _sim_collab_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(sim_collab_gennodejs)
add_dependencies(sim_collab_gennodejs sim_collab_generate_messages_nodejs)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS sim_collab_generate_messages_nodejs)

### Section generating for lang: genpy
### Generating Messages

### Generating Services
_generate_srv_py(sim_collab
  "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/sim_collab
)

### Generating Module File
_generate_module_py(sim_collab
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/sim_collab
  "${ALL_GEN_OUTPUT_FILES_py}"
)

add_custom_target(sim_collab_generate_messages_py
  DEPENDS ${ALL_GEN_OUTPUT_FILES_py}
)
add_dependencies(sim_collab_generate_messages sim_collab_generate_messages_py)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ucar/gazebo_ws/src/sim_collab/srv/DetectWarehouse.srv" NAME_WE)
add_dependencies(sim_collab_generate_messages_py _sim_collab_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(sim_collab_genpy)
add_dependencies(sim_collab_genpy sim_collab_generate_messages_py)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS sim_collab_generate_messages_py)



if(gencpp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/sim_collab)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/sim_collab
    DESTINATION ${gencpp_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_cpp)
  add_dependencies(sim_collab_generate_messages_cpp geometry_msgs_generate_messages_cpp)
endif()

if(geneus_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/sim_collab)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/sim_collab
    DESTINATION ${geneus_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_eus)
  add_dependencies(sim_collab_generate_messages_eus geometry_msgs_generate_messages_eus)
endif()

if(genlisp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/sim_collab)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/sim_collab
    DESTINATION ${genlisp_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_lisp)
  add_dependencies(sim_collab_generate_messages_lisp geometry_msgs_generate_messages_lisp)
endif()

if(gennodejs_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/sim_collab)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/sim_collab
    DESTINATION ${gennodejs_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_nodejs)
  add_dependencies(sim_collab_generate_messages_nodejs geometry_msgs_generate_messages_nodejs)
endif()

if(genpy_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/sim_collab)
  install(CODE "execute_process(COMMAND \"/usr/bin/python3\" -m compileall \"${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/sim_collab\")")
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/sim_collab
    DESTINATION ${genpy_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_py)
  add_dependencies(sim_collab_generate_messages_py geometry_msgs_generate_messages_py)
endif()
