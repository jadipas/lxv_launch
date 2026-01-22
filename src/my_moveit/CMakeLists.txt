cmake_minimum_required(VERSION 3.5)
project(my_moveit)

# Ensure C++17 standard is used
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


find_package(
  ament_cmake REQUIRED
  rclpy
  geometry_msgs
  sensor_msgs
  )
find_package(control_msgs REQUIRED)
find_package(franka_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(Eigen3 REQUIRED)

# Add the include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

# # Define the source files for nodes
# add_executable(robot_state_model_publisher src/robot_state_model_publisher.cpp)
# target_link_libraries(robot_state_model_publisher
#   ${rclcpp_LIBRARIES}
#   ${rclcpp_components_LIBRARIES}
# )
# ament_target_dependencies(robot_state_model_publisher
#     rclcpp
#     sensor_msgs
#     geometry_msgs
#     std_msgs
#     moveit_ros_planning_interface
#     moveit_ros_planning
#     moveit_core
# )
# install(TARGETS robot_state_model_publisher
#   DESTINATION lib/${PROJECT_NAME}
# )
# add_executable(dual_robot_state_model_publisher src/dual_robot_state_model_publisher.cpp)
# target_link_libraries(dual_robot_state_model_publisher
#   ${rclcpp_LIBRARIES}
#   ${rclcpp_components_LIBRARIES}
# )
# ament_target_dependencies(dual_robot_state_model_publisher
#     rclcpp
#     sensor_msgs
#     geometry_msgs
#     std_msgs
#     moveit_ros_planning_interface
#     moveit_ros_planning
#     moveit_core
# )
# install(TARGETS dual_robot_state_model_publisher
#   DESTINATION lib/${PROJECT_NAME}
# )


# Define a function to simplify adding nodes
function(add_my_node node_name)
  add_executable(${node_name} src/nodes/${node_name}.cpp)
  target_link_libraries(${node_name}
    my_moveit_utils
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
  )
  install(TARGETS ${node_name}
    DESTINATION lib/${PROJECT_NAME}
  )
endfunction()

# Add nodes using the function
add_my_node(robot_state_model_publisher)

# Create a library for utility functions (organized by directory)
add_library(my_moveit_utils
  src/utils/string_utils.cpp
  src/utils/pose_utils.cpp
  src/utils/moveit_helpers.cpp
  src/utils/csv_trajectory.cpp
  src/utils/command_estimator.cpp
  src/gripper_utils.cpp
  src/fsm/pick_and_place_fsm.cpp
)
target_include_directories(my_moveit_utils PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(my_moveit_utils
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
install(TARGETS my_moveit_utils
  EXPORT my_moveit_utils
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch rviz config
  DESTINATION share/${PROJECT_NAME}
)

# Install Python scripts
install(
  PROGRAMS
  scripts/keyboard_input.py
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


ament_package()
