# Launch Organization (`launch/`)

This directory contains launch entry points for `lxv_bringup`.

## Available launch files

### System launch files (`launch/systems`)

- `demo.launch.py`
- `moveit_gazebo_bringup.launch.py`
- `moveit_real_bringup.launch.py`
- `moveit_real_servo_bringup.launch.py`
- `servo_robot_command_gazebo_bringup.launch.py`
- `servo_robot_command_real_bringup.launch.py`

### Component launch files (`launch/components`)

- `robot_description.launch.py`
- `gazebo.launch.py`
- `controllers.launch.py`
- `moveit_bringup.launch.py`
- `servo.launch.py`
- `rviz.launch.py`
- `rosbag.launch.py`

### Test launch files (`launch/tests`)

- `controllers_test.launch.py`

## Quick start

```bash
# Gazebo + MoveIt stack
ros2 launch lxv_bringup systems/moveit_gazebo_bringup.launch.py

# Real/fake hardware MoveIt stack
ros2 launch lxv_bringup systems/moveit_real_bringup.launch.py use_fake_hardware:=true

# Servo + command node (simulation)
ros2 launch lxv_bringup systems/servo_robot_command_gazebo_bringup.launch.py
```

## External dependencies

These launch files expect external packages to be installed and discoverable:

- `franka_ros2` / `franka_description` / `franka_hardware`
- MoveIt 2 packages (`moveit_ros_move_group`, `moveit_servo`, planners)
- ROS 2 control stack (`controller_manager`, controllers)
- Gazebo (for simulation launch paths)

For exact package-level dependencies, see `src/lxv_bringup/package.xml`.
