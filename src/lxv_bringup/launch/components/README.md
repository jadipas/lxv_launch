# Component Launch Files (`launch/components`)

This folder provides reusable launch components used by system-level bringup launch files.

## Components

- `robot_description.launch.py`: URDF/xacro + robot_state_publisher setup.
- `gazebo.launch.py`: Gazebo world and simulation bridge setup.
- `controllers.launch.py`: ros2_control controller manager and controller spawners.
- `moveit_bringup.launch.py`: `move_group` configuration and planning pipeline setup.
- `servo.launch.py`: MoveIt Servo node setup.
- `rviz.launch.py`: RViz with base or MoveIt-specific config.
- `rosbag.launch.py`: bag recording and optional control-node-based start/stop.

## Examples

```bash
ros2 launch lxv_bringup components/robot_description.launch.py
ros2 launch lxv_bringup components/controllers.launch.py
ros2 launch lxv_bringup components/moveit_bringup.launch.py
ros2 launch lxv_bringup components/rosbag.launch.py
```

## Rosbag output directory

`rosbag.launch.py` resolves output path in this order:

1. `bag_output_path` launch argument (if set)
2. `LXV_BRINGUP_BAG_DIR` environment variable
3. `MY_MOVEIT_BAG_DIR` environment variable (legacy fallback)
4. `${HOME}/lxv_bringup_bags`

## Dependency note

These components require external stacks from `franka_ros2`, MoveIt2, and ros2_control to be installed.
See `src/lxv_bringup/package.xml` for the concrete dependency list.
