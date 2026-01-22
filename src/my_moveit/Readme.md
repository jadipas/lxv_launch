# my_moveit

Minimal MoveIt2 bringup for FR3/FER that exposes just the core nodes you need
(robot description, controllers, move_group, RViz, Gazebo, Servo). The intent is
to start the bare minimum stack and then run your own custom nodes on top.

## Prerequisites

### System
- Ubuntu + a ROS 2 distro that ships MoveIt 2 (Humble or newer, ideally Jazzy).
- `colcon` and `rosdep` available in your environment.

### Required ROS 2 packages
- **MoveIt 2:** `moveit_ros_move_group`, `moveit_ros_planning_interface`,
  `moveit_servo`, `moveit_core`, `moveit_msgs`.
- **Franka model:** `franka_description` (URDF/SRDF/xacro).
- **Controllers:** `controller_manager`, `joint_state_publisher`,
  `robot_state_publisher`.
- **Visualization:** `rviz2`.
- **Gazebo (simulation only):** `ros_gz_sim`, `ros_gz_bridge`.
- **Real robot only:** `franka_ros2` (driver + hardware interface).

### Workspace setup
```bash
# From your ROS 2 workspace root
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select my_moveit
source install/setup.bash
```

If you keep `franka_description` (and `franka_ros2` for real hardware) in a
separate workspace, source both workspaces:
```bash
source ~/franka_ros2_ws/install/setup.bash
source ~/my_ros2_ws/install/setup.bash
```

### Real robot prerequisites
- Robot connected via Ethernet and reachable (default IP: `192.168.0.201`).
- FCI enabled, user stop released, brakes released.
- Correct controller interface for real hardware (see below).

## Configuration Notes

- **Controller interface mode** is selected in the controller YAMLs in
  `config/`:
  - **Fake hardware / Gazebo:** `position`
  - **Real hardware:** `effort`
- The Servo configuration lives in `config/servo.yaml`.

## Quickstart Examples

### Fake hardware (fast local planning)
```bash
ros2 launch my_moveit systems/moveit_real_bringup.launch.py \
  use_fake_hardware:=true load_gripper:=false
```

### Gazebo simulation
```bash
ros2 launch my_moveit systems/moveit_gazebo_bringup.launch.py

# With a custom world and no RViz
ros2 launch my_moveit systems/moveit_gazebo_bringup.launch.py \
  world:=custom_world.sdf use_rviz:=false
```

### Real robot
```bash
ros2 launch my_moveit systems/moveit_real_bringup.launch.py \
  use_fake_hardware:=false robot_ip:=192.168.0.201
```

## Minimal Stack (bare minimum nodes)

Use this when you want full control over what runs and in what order:
```bash
# 1) Robot description + ros2_control
ros2 launch my_moveit components/robot_description.launch.py \
  ros2_control:=true use_fake_hardware:=true

# 2) Controllers
ros2 launch my_moveit components/controllers.launch.py

# 3) MoveIt move_group
ros2 launch my_moveit components/moveit_bringup.launch.py use_sim_time:=false

# 4) RViz (optional)
ros2 launch my_moveit components/rviz.launch.py
```

## Servo Example

Launch Servo and drive with keyboard input:
```bash
ros2 launch my_moveit components/servo.launch.py
ros2 run my_moveit keyboard_input.py
```

## More Info

- Launch structure and component descriptions: `launch/README.md`
- System-level bringup details: `launch/systems/README.md`
