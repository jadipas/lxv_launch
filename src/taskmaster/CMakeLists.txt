cmake_minimum_required(VERSION 3.5)
project(taskmaster)

# Ensure C++17 standard is used
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(smacc2 REQUIRED)
find_package(lxv_bringup REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)

function(add_taskmaster_node node_name)
  add_executable(${node_name} src/nodes/${node_name}.cpp)
  ament_target_dependencies(${node_name}
    rclcpp
    geometry_msgs
    std_msgs
    std_srvs
    lxv_bringup
  )
  install(TARGETS ${node_name}
    DESTINATION lib/${PROJECT_NAME}
  )
endfunction()

add_taskmaster_node(task_parameter_sampler_node)
add_taskmaster_node(task_frame_provider_node)
add_taskmaster_node(target_pose_generator_node)
add_taskmaster_node(task_state_machine_node)
add_taskmaster_node(task_state_machine_smacc2_node)

ament_target_dependencies(task_frame_provider_node
  tf2_ros
)

ament_target_dependencies(target_pose_generator_node
  tf2
  tf2_geometry_msgs
)

ament_target_dependencies(task_state_machine_smacc2_node
  smacc2
)
target_link_libraries(task_state_machine_smacc2_node
  Boost::thread
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
