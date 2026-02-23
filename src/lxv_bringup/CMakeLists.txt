cmake_minimum_required(VERSION 3.5)
project(lxv_bringup)

# Ensure C++17 standard is used
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(franka_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Franka REQUIRED)
find_package(franka_ros2 REQUIRED)
find_package(franka_hardware REQUIRED)



# Add the include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

# # Define the source files for nodes


# Define a function to simplify adding nodes
function(add_lxv_node node_name)
  cmake_parse_arguments(AMN "" "DIR" "" ${ARGN})
  if (AMN_DIR)
    set(node_src ${AMN_DIR}/${node_name}.cpp)
  else()
    set(node_src src/nodes/${node_name}.cpp)
  endif()
  add_executable(${node_name} ${node_src})
  target_link_libraries(${node_name}
    lxv_bringup_utils
    ${rclcpp_LIBRARIES}
    ${rclcpp_components_LIBRARIES}
  )
  ament_target_dependencies(${node_name}
    rclcpp
    sensor_msgs
    geometry_msgs
    std_msgs
    moveit_ros_planning_interface
    moveit_ros_planning
    moveit_core
    franka_hardware
    franka_ros2
  )
  install(TARGETS ${node_name}
    DESTINATION lib/${PROJECT_NAME}
  )
endfunction()

# Add nodes using the function
add_lxv_node(command_estimator_node)
add_lxv_node(trajectory_planner_node)
add_lxv_node(robot_command_node)
add_lxv_node(motion_executor_node)
add_lxv_node(operation_monitor_node)
add_lxv_node(jacobian_publisher_node)
add_lxv_node(move_keyboard_node)
add_lxv_node(trajectory_playback_controller_node)

# Only this node uses libfranka directly.
target_link_libraries(jacobian_publisher_node Franka::Franka)

ament_target_dependencies(command_estimator_node
  control_msgs
  moveit_msgs
)
ament_target_dependencies(trajectory_planner_node
  moveit_msgs
)
ament_target_dependencies(robot_command_node
  control_msgs
  moveit_msgs
  std_srvs
)
ament_target_dependencies(motion_executor_node
  rclcpp_action
)
ament_target_dependencies(operation_monitor_node
  franka_msgs
  std_srvs
)
ament_target_dependencies(jacobian_publisher_node
  franka_ros2
  franka_hardware
)
ament_target_dependencies(trajectory_playback_controller_node
  control_msgs
  sensor_msgs
  moveit_msgs
  rclcpp_action
)

set(LXV_BRINGUP_UTILS_SOURCES
  src/utils/string_utils.cpp
  src/utils/pose_utils.cpp
  src/utils/moveit_helpers.cpp
  src/utils/csv_trajectory.cpp
  src/utils/command_estimator.cpp
  src/utils/gripper_utils.cpp
)

# Create a library for utility functions (organized by directory)
add_library(lxv_bringup_utils ${LXV_BRINGUP_UTILS_SOURCES})
target_include_directories(lxv_bringup_utils PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(lxv_bringup_utils
  rclcpp
  rclcpp_action
  geometry_msgs
  trajectory_msgs
  control_msgs
  franka_msgs
  moveit_ros_planning_interface
  moveit_core
  moveit_msgs
)

# Install the library
install(TARGETS lxv_bringup_utils
  EXPORT lxv_bringup_utils
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CollisionEvent.msg"
  "msg/OperationStatus.msg"
  "msg/PhaseTarget.msg"
  "msg/TrajectoryPlaybackControl.msg"
  "msg/TrajectoryPlaybackState.msg"
  "action/ExecuteTrajectoryPlayback.action"
  DEPENDENCIES geometry_msgs
  moveit_msgs
  builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)


install(
  DIRECTORY launch rviz config srdf
  DESTINATION share/${PROJECT_NAME}
)

# Install Python scripts
install(
  PROGRAMS
  scripts/keyboard_input.py
  scripts/command_estimator_ui.py
  scripts/robot_command_ui.py
  scripts/rosbag_control_node.py
  scripts/publish_reflex.py
  DESTINATION lib/${PROJECT_NAME}
)


# Install package.xml
install(FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)


install(DIRECTORY
  models
  DESTINATION share/${PROJECT_NAME}
)




rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")
target_link_libraries(motion_executor_node "${cpp_typesupport_target}")
target_link_libraries(operation_monitor_node "${cpp_typesupport_target}")
target_link_libraries(trajectory_playback_controller_node "${cpp_typesupport_target}")

ament_package()
