# ROS 2 Nodes (`src/nodes`)

This directory contains the executable node implementations for `lxv_bringup`.

## Current executables

These targets are defined in `src/lxv_bringup/CMakeLists.txt`:

- `command_estimator_node`
- `trajectory_planner_node`
- `robot_command_node`
- `motion_executor_node`
- `operation_monitor_node`
- `jacobian_publisher_node`
- `move_keyboard_node`
- `trajectory_playback_controller_node`

## Related package split

Task-level state machine and orchestration nodes were moved to `taskmaster`:

- `src/taskmaster/src/nodes/task_parameter_sampler_node.cpp`
- `src/taskmaster/src/nodes/task_frame_provider_node.cpp`
- `src/taskmaster/src/nodes/target_pose_generator_node.cpp`
- `src/taskmaster/src/nodes/task_state_machine_node.cpp`
- `src/taskmaster/src/nodes/task_state_machine_smacc2_node.cpp`

## Dependencies (high level)

`lxv_bringup` is standalone in this workspace, but depends on external ROS 2 stacks:

- `franka_ros2` and `franka_hardware`
- `Franka` (libfranka)
- MoveIt 2 (`moveit_ros_planning_interface`, `moveit_core`, `moveit_msgs`)
- ROS 2 control and message packages listed in `src/lxv_bringup/package.xml`

## Quick run examples

```bash
ros2 run lxv_bringup robot_command_node
ros2 run lxv_bringup motion_executor_node
ros2 run lxv_bringup trajectory_playback_controller_node
```
