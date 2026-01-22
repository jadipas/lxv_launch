# MoveIt System Launch Files

System-level launch files for complete MoveIt environments. Each combines modular components with appropriate timing and configuration.

## Available Systems

### 1. Gazebo Simulation (`moveit_gazebo_bringup.launch.py`)

Complete MoveIt + Gazebo simulation with ros_gz integration.

**Use Case:** Full simulation testing with physics, sensors, and visualization.

**Prerequisites:**
```bash
# Source both workspaces (required for franka_description)
source ~/franka_ros2_ws/install/setup.bash
source ~/my_ros2_ws/install/setup.bash
```

**Launch:**
```bash
# Basic launch with gripper
ros2 launch my_moveit systems/moveit_gazebo_bringup.launch.py

# Without RViz GUI
ros2 launch my_moveit systems/moveit_gazebo_bringup.launch.py use_rviz:=false

# Custom world file
ros2 launch my_moveit systems/moveit_gazebo_bringup.launch.py world:=custom_world.sdf
```

**Arguments:**
- `arm_id` (default: `fr3`) - Robot arm model
- `load_gripper` (default: `true`) - Include gripper in simulation
- `use_rviz` (default: `true`) - Launch RViz visualization
- `rviz_config` (default: `''`) - Custom RViz config path
- `world` (default: `empty.sdf`) - Gazebo world file
- `gui` (default: `true`) - Show Gazebo GUI

**Components:**
1. Robot description (URDF with Gazebo plugins)
2. Gazebo simulation environment
3. Controllers (position control via gz_ros2_control)
4. MoveIt move_group
5. RViz visualization

---

### 2. Real Robot Bringup (`moveit_real_bringup.launch.py`)

MoveIt for real or fake hardware (no Gazebo). Supports local testing before connecting to actual robot.

**Use Case:** 
- **Fake hardware:** Local development and testing without robot or simulation
- **Real hardware:** Production control of physical Franka robot

#### A. Fake Hardware (Local Testing)

Test MoveIt planning and execution logic locally without Gazebo or physical robot.

**Prerequisites:**
```bash
# Source both workspaces
source ~/franka_ros2_ws/install/setup.bash
source ~/my_ros2_ws/install/setup.bash
```

**Launch:**
```bash
# Basic fake hardware with gripper (gripper controller will fail - see note below)
ros2 launch my_moveit systems/moveit_real_bringup.launch.py use_fake_hardware:=true

# Recommended: Fake hardware WITHOUT gripper for testing
ros2 launch my_moveit systems/moveit_real_bringup.launch.py use_fake_hardware:=true load_gripper:=false

# Without RViz
ros2 launch my_moveit systems/moveit_real_bringup.launch.py use_fake_hardware:=true use_rviz:=false
```

**⚠️ Gripper Note for Fake Hardware:**
The gripper controller will **fail to spawn** with fake hardware because finger joint interfaces are not exposed in fake hardware mode (only available in Gazebo or real hardware). For fake hardware testing, set `load_gripper:=false`.

**What You Get:**
- Simulated joint states (fake sensors)
- Full MoveIt planning
- Trajectory execution (commands go to fake hardware interface)
- RViz visualization
- No physics simulation

#### B. Real Hardware (Physical Robot)

Connect to actual Franka robot for production control.

**Prerequisites:**
- Robot connected via Ethernet
- Robot IP configured (default: `192.168.0.201`)
- FCI (Franka Control Interface) enabled on robot
- User stop released, brakes released

**Launch:**
```bash
# Connect to real robot
ros2 launch my_moveit systems/moveit_real_bringup.launch.py \
    use_fake_hardware:=false \
    robot_ip:=192.168.0.201

# Without gripper
ros2 launch my_moveit systems/moveit_real_bringup.launch.py \
    use_fake_hardware:=false \
    robot_ip:=192.168.0.201 \
    load_gripper:=false
```

**What You Get:**
- Real joint states from robot
- MoveIt planning with real robot model
- Trajectory execution on physical robot (effort control)
- Franka gripper action server (if `load_gripper:=true`)
- RViz visualization
- Safety features from franka_ros2

**Arguments:**
- `arm_id` (default: `fr3`) - Robot arm model
- `robot_ip` (default: `192.168.0.201`) - Robot IP address
- `load_gripper` (default: `true`) - Include gripper
- `use_fake_hardware` (default: `true`) - Use fake (true) or real (false) hardware
- `fake_sensor_commands` (default: `false`) - Fake sensor commands in fake hardware mode
- `use_rviz` (default: `true`) - Launch RViz
- `rviz_config` (default: `''`) - Custom RViz config

**Components:**
1. Robot description (URDF with ros2_control)
2. Controllers (fake or real hardware interface)
3. MoveIt move_group
4. RViz visualization
5. Franka gripper action server (real hardware only)

---

## Comparison Matrix

| Feature | Gazebo Sim | Fake Hardware | Real Hardware |
|---------|-----------|---------------|---------------|
| **Physics simulation** | ✅ Full physics | ❌ No physics | ✅ Real world |
| **Startup time** | ~15s | ~8s | ~8-10s |
| **Gripper control** | ✅ Position control | ❌ Not available | ✅ Action server |
| **Controller type** | Position | Position | Effort |
| **Hardware required** | None | None | Franka robot |
| **Safety features** | Sim only | None | Full FCI safety |
| **Use case** | Full sim testing | Quick logic tests | Production |

---

## Workflow Recommendations

### Development Workflow

1. **Quick iteration** → Use **fake hardware**
   ```bash
   ros2 launch my_moveit systems/moveit_real_bringup.launch.py use_fake_hardware:=true load_gripper:=false
   ```
   - Fast startup (~8s)
   - Test planning logic, parameters, configurations
   - No gripper for simplicity

2. **Full simulation testing** → Use **Gazebo**
   ```bash
   ros2 launch my_moveit systems/moveit_gazebo_bringup.launch.py
   ```
   - Full physics validation
   - Gripper testing
   - Collision detection
   - Sensor simulation

3. **Robot deployment** → Use **real hardware**
   ```bash
   ros2 launch my_moveit systems/moveit_real_bringup.launch.py use_fake_hardware:=false robot_ip:=192.168.0.201
   ```
   - Production control
   - Real-world validation

---

## Troubleshooting

### Controllers not spawning
- **Gazebo:** Increase `controllers_delayed` period in launch file (default: 8s)
- **Real hardware:** Check robot network connection, ensure FCI is enabled
- **Fake hardware:** Should spawn quickly (~2-3s), check ros2_control logs

### Gripper fails with fake hardware
This is **expected behavior**. Finger joint interfaces are not exposed in fake hardware mode. Use `load_gripper:=false` for fake hardware testing.

### MoveIt execution fails
- Check controllers are active: `ros2 control list_controllers`
- Verify joint states: `ros2 topic echo /joint_states`
- Check MoveIt sees controllers in move_group logs

### TF errors
Static transform from `world` to `{arm_id}_link0` is automatically published. If using custom frames, adjust the static_transform_publisher node.

---

## Architecture

All system launches follow this pattern:

```
robot_description.launch.py (computes URDF/SRDF once)
    ↓ (shares via LaunchConfiguration)
    ├─→ controllers.launch.py
    ├─→ moveit_bringup.launch.py
    └─→ rviz.launch.py
```

This ensures:
- Single source of truth for robot model
- No duplicate xacro computation
- Consistent URDF/SRDF across all nodes
