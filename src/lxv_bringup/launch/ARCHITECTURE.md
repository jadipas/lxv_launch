# Launch Architecture (`lxv_bringup`)

## Layers

1. **Component layer** (`launch/components/*.launch.py`)
   - Reusable launch units for robot description, controllers, MoveIt, Servo, RViz, Gazebo, and rosbag.
2. **System layer** (`launch/systems/*.launch.py`)
   - End-to-end bringup flows composed from component launch files.
3. **Task layer** (`taskmaster` package)
   - Task-state-machine orchestration built on top of `lxv_bringup` runtime nodes.

## Component responsibilities

- `robot_description.launch.py`: URDF/xacro and robot state publishing.
- `controllers.launch.py`: ros2_control controller manager and controller spawning.
- `moveit_bringup.launch.py`: MoveIt `move_group` with kinematics/planner/joint-limit config.
- `servo.launch.py`: MoveIt Servo runtime.
- `rviz.launch.py`: visualization profile selection.
- `gazebo.launch.py`: simulation world/runtime.
- `rosbag.launch.py`: data capture with optional command-based control.

## System compositions

- `systems/moveit_real_bringup.launch.py`: real/fake hardware MoveIt bringup.
- `systems/moveit_gazebo_bringup.launch.py`: Gazebo simulation + MoveIt bringup.
- `systems/moveit_real_servo_bringup.launch.py`: MoveIt + Servo on real/fake hardware.
- `systems/servo_robot_command_real_bringup.launch.py`: MoveIt + Servo + robot command node.
- `systems/servo_robot_command_gazebo_bringup.launch.py`: simulation variant of the above.
- `systems/demo.launch.py`: quick integrated demo environment.

## External package dependencies

This launch stack is standalone in-repo but depends on installed external stacks:

- `franka_ros2` (`franka_description`, `franka_hardware`, controllers)
- MoveIt2 packages
- ros2_control packages
- Gazebo (for simulation paths)

See `src/lxv_bringup/package.xml` for the explicit dependency list used by the package.
