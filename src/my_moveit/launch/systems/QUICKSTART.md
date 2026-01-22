# Quick Start Guide

## Test Locally (Fake Hardware)

Fastest way to test MoveIt without robot or Gazebo:

```bash
# Source both workspaces (franka_ros2_ws first, then my_ros2_ws)
source ~/franka_ros2_ws/install/setup.bash
source ~/my_ros2_ws/install/setup.bash

# Launch (without gripper for simplicity)
ros2 launch my_moveit systems/moveit_real_bringup.launch.py \
    use_fake_hardware:=true \
    load_gripper:=false
```

**What happens:**
- ✅ Robot state publisher (fake joint states)
- ✅ MoveIt move_group (planning)
- ✅ RViz (visualization)
- ✅ Full planning + execution testing
- ⚡ Fast startup (~8 seconds)

---

## Full Simulation (Gazebo)

Complete physics simulation with gripper:

```bash
# Source both workspaces
source ~/franka_ros2_ws/install/setup.bash
source ~/my_ros2_ws/install/setup.bash

# Launch
ros2 launch my_moveit systems/moveit_gazebo_bringup.launch.py
```

**What happens:**
- ✅ Gazebo physics simulation
- ✅ Position controllers
- ✅ Gripper control
- ✅ MoveIt planning + execution
- ✅ RViz visualization
- ⏱️ Slower startup (~15 seconds)

---

## Real Robot

Connect to physical Franka robot:

```bash
# Source both workspaces
source ~/franka_ros2_ws/install/setup.bash
source ~/my_ros2_ws/install/setup.bash

# Launch
ros2 launch my_moveit systems/moveit_real_bringup.launch.py \
    use_fake_hardware:=false \
    robot_ip:=192.168.0.201
```

**Prerequisites:**
- Robot powered on and connected via Ethernet
- FCI enabled
- User stop released

**What happens:**
- ✅ Real hardware interface
- ✅ Effort controllers
- ✅ Franka gripper action server
- ✅ MoveIt with real robot
- ✅ Full safety features

---

## Quick Tests

### Verify controllers are active
```bash
ros2 control list_controllers
```

Expected output:
```
joint_state_broadcaster[joint_state_broadcaster/JointStateBroadcaster] active
fr3_arm_controller[joint_trajectory_controller/JointTrajectoryController] active
```

### Test MoveIt planning (in RViz)
1. Open RViz Motion Planning panel
2. Set goal state by dragging interactive marker
3. Click "Plan"
4. Click "Execute"

### Test from command line
```bash
# Install MoveIt commander (if not already installed)
pip3 install pymoveit2

# Simple test script
python3 -c "
from moveit_msgs.msg import DisplayTrajectory
import rclpy
print('MoveIt is ready!')
"
```

---

## Switching Between Modes

| Mode | Command | Use Case |
|------|---------|----------|
| **Fake** | `use_fake_hardware:=true load_gripper:=false` | Quick dev/testing |
| **Gazebo** | `moveit_gazebo_bringup.launch.py` | Full simulation |
| **Real** | `use_fake_hardware:=false robot_ip:=X.X.X.X` | Production |

---

## Common Issues

**Problem:** Controllers not spawning  
**Solution:** Wait longer or check `ros2 control list_controllers`

**Problem:** Gripper fails with fake hardware  
**Solution:** Use `load_gripper:=false` (expected behavior)

**Problem:** MoveIt execution aborts  
**Solution:** Verify controllers active and joint_states publishing

**Problem:** TF errors  
**Solution:** Static TF world→fr3_link0 is auto-published

---

## Next Steps

1. **Test fake hardware first** (fastest iteration)
2. **Validate in Gazebo** (full physics)
3. **Deploy to real robot** (production)

See `systems/README.md` for detailed documentation.
