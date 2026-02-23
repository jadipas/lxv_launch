# lxv_launch

ROS 2 workspace focused on **Franka FR3 bringup, motion execution, and task orchestration**.

This repository is organized around two packages:

- `lxv_bringup`: robot bringup, MoveIt/Servo integration, execution nodes, custom interfaces.
- `taskmaster`: task-level state machines and orchestration nodes built on top of `lxv_bringup`.

## Package Overview

### `lxv_bringup`

`lxv_bringup` is the runtime foundation package. It provides:

- Launch stack for components and full systems (real/fake hardware and Gazebo).
- Core execution and support nodes, including:
  - `motion_executor_node`
  - `trajectory_playback_controller_node`
  - `robot_command_node`
  - `trajectory_planner_node`
  - `operation_monitor_node`
  - `command_estimator_node`
  - `jacobian_publisher_node`
  - `move_keyboard_node`
- Custom ROS interfaces (`msg/` + `action/`) used by execution and orchestration.
- Shared utility library used by package executables.

### `taskmaster`

`taskmaster` provides higher-level sequencing and task logic:

- Task parameter sampling and frame/target generation.
- State machine nodes:
  - `task_state_machine_node`
  - `task_state_machine_smacc2_node`
- System launch files that compose `taskmaster` + `lxv_bringup` into full workflows.

## High-Level Architecture

1. `lxv_bringup` launches robot description, controllers, MoveIt, Servo, RViz, and rosbag components.
2. `lxv_bringup` execution nodes perform planning/playback/command execution.
3. `taskmaster` publishes goals and phase transitions, and coordinates execution flow.

## External Dependencies

This workspace is standalone in layout, but depends on installed ROS 2 packages, including:

- `franka_ros2` stack (`franka_description`, `franka_hardware`, `franka_gripper`, etc.)
- MoveIt 2 (`moveit_ros_move_group`, planning interfaces, planners, Servo)
- `ros2_control` / controller manager and standard controllers
- `smacc2` (for `taskmaster` SMACC node)

See each package manifest for exact dependency lists:

- `src/lxv_bringup/package.xml`
- `src/taskmaster/package.xml`

## Repository Layout

```text
src/
  lxv_bringup/
    launch/
      components/
      systems/
      tests/
    src/nodes/
    src/utils/
    include/lxv_bringup/
    msg/
    action/
    config/
  taskmaster/
    launch/systems/
    src/nodes/
    config/
```

## Quick Start

From workspace root:

```bash
colcon build --packages-select lxv_bringup taskmaster
source install/setup.bash
```

Example launches:

```bash
# MoveIt + Gazebo bringup
ros2 launch lxv_bringup systems/moveit_gazebo_bringup.launch.py

# MoveIt bringup on real/fake hardware
ros2 launch lxv_bringup systems/moveit_real_bringup.launch.py use_fake_hardware:=true

# Taskmaster orchestration on real/fake hardware
ros2 launch taskmaster systems/fsm_real.launch.py
```

## Notes

- The repository is intentionally cleaned to keep only actively used nodes, launch files, and interfaces.
- The package license fields are currently set to `TO DO` and should be finalized before public release.
