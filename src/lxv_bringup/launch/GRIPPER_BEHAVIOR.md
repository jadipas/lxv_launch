# Franka Gripper Control Behavior

## Overview

The Franka gripper behaves **differently across hardware modes** due to design decisions in `franka_description` and the Franka Control Interface (FCI). This document explains the expected behavior and how to properly configure gripper control.

## Hardware Mode Comparison

| Hardware Mode | Hand Links | Finger Joint Interfaces | Controller Method | Status |
|--------------|------------|------------------------|-------------------|---------|
| **Gazebo** | ✅ Present | ✅ Exposed (`finger_joint1/position`) | `fr3_gripper_controller` (JointTrajectoryController) | ✅ Works |
| **Fake Hardware** | ✅ Present | ❌ **NOT Exposed** | N/A | ❌ Controller fails |
| **Real Hardware** | ✅ Physical | ❌ NOT in ros2_control | `franka_gripper` action server | ✅ Works (via action) |

## Root Cause

In `franka_description/robots/common/franka_arm.ros2_control.xacro`:

```xml
<xacro:if value="${gazebo and hand}">
  <xacro:configure_joint joint_name="${arm_prefix}${arm_id}_finger_joint1" initial_position="0.0" />
</xacro:if>
```

**The finger joints are ONLY exposed when `gazebo:=true AND hand:=true`.**

### Why This Design?

1. **Real Hardware**: Franka's gripper uses a specialized communication protocol (FCI) and is controlled via action servers (`franka_gripper/grasp`, `franka_gripper/move`, etc.), not standard ros2_control joint interfaces.

2. **Fake Hardware**: Mock components don't need gripper joints because:
   - There's no physical gripper to test
   - The gripper action server can't be simulated with fake hardware
   - It's meant for testing arm motion planning, not gripper manipulation

3. **Gazebo**: Needs actual joint interfaces so the physics simulator can:
   - Calculate collision geometry for fingers
   - Control finger positions via controllers
   - Simulate grasp physics

## Expected Behavior by Mode

### Gazebo Mode (`gazebo:=true, use_fake_hardware:=false`)

**Configuration:**
```bash
ros2 launch lxv_bringup demo.launch.py \
  gazebo:=true \
  use_fake_hardware:=false \
  load_gripper:=true
```

**Behavior:**
- ✅ Finger joints exposed: `fr3_finger_joint1/position`, `fr3_finger_joint2/position`
- ✅ `fr3_gripper_controller` activates successfully
- ✅ Can command gripper via: `ros2 action send_goal /fr3_gripper_controller/follow_joint_trajectory ...`
- ✅ MoveIt can plan gripper open/close motions

**Exposed Interfaces:**
```
fr3_finger_joint1/position [available] [claimed by gripper_controller]
fr3_finger_joint2/position [available] [claimed by gripper_controller]
```

### Fake Hardware Mode (`use_fake_hardware:=true, gazebo:=false`)

**Configuration:**
```bash
ros2 launch lxv_bringup controllers_test.launch.py \
  use_fake_hardware:=true \
  load_gripper:=false  # ← MUST be false!
```

**Behavior with `load_gripper:=true` (WRONG):**
- ❌ Finger joints NOT exposed (only arm joints fr3_joint1-7 available)
- ❌ `fr3_gripper_controller` spawner fails with:
  ```
  [WARN] Unable to activate controller 'fr3_gripper_controller' 
         since command interface 'fr3_finger_joint1/position' is not available
  ```
- ⚠️  This is **expected behavior**, not a bug!

**Behavior with `load_gripper:=false` (CORRECT):**
- ✅ Only arm controllers loaded
- ✅ All arm joints work correctly
- ✅ Suitable for testing arm motion planning without gripper

**Use Case:** Testing arm trajectories, MoveIt configurations, or application logic that doesn't require gripper manipulation.

### Real Hardware Mode (`use_fake_hardware:=false, gazebo:=false, robot_ip:=<IP>`)

**Configuration:**
```bash
ros2 launch lxv_bringup systems/moveit_real_bringup.launch.py \
  robot_ip:=192.168.0.201 \
  use_fake_hardware:=false \
  load_gripper:=true
```

**Behavior:**
- ✅ Arm joints work via ros2_control (`fr3_arm_controller`)
- ❌ Finger joints NOT in ros2_control (by design)
- ✅ Gripper controlled via `franka_gripper` package action servers:
  - `/franka_gripper/grasp` - Grasp with force control
  - `/franka_gripper/move` - Move to position
  - `/franka_gripper/homing` - Home the gripper

**Gripper Control Example:**
```bash
# Grasp an object
ros2 action send_goal /franka_gripper/grasp franka_msgs/action/Grasp \
  "{width: 0.02, speed: 0.1, force: 50.0, epsilon: {inner: 0.005, outer: 0.005}}"

# Open gripper
ros2 action send_goal /franka_gripper/move franka_msgs/action/Move \
  "{width: 0.08, speed: 0.1}"
```

**Important:** Don't expect `fr3_gripper_controller` to work with real hardware. It's not designed for it.

## Configuration Guidelines

### Testing with Fake Hardware ✅
```yaml
# controllers_test.launch.py
use_fake_hardware: true
load_gripper: false  # ← Always false
gazebo: false
```

### Gazebo Simulation with Gripper ✅
```yaml
# demo.launch.py
gazebo: true
use_fake_hardware: false
load_gripper: true  # ← Works because gazebo:=true
```

### Real Robot with Gripper ✅
```yaml
# systems/moveit_real_bringup.launch.py
use_fake_hardware: false
gazebo: false
robot_ip: "192.168.0.201"
load_gripper: true  # ← For hand geometry, not controller
# Use franka_gripper action server for control
```

## Troubleshooting

### Error: "Unable to activate controller 'fr3_gripper_controller'"

**Cause:** You set `load_gripper:=true` with `use_fake_hardware:=true` and `gazebo:=false`.

**Solution:**
```bash
# Option 1: Disable gripper for fake hardware
ros2 launch lxv_bringup controllers_test.launch.py load_gripper:=false

# Option 2: Use Gazebo if you need gripper testing
ros2 launch lxv_bringup demo.launch.py gazebo:=true load_gripper:=true
```

### How to Check Available Interfaces

While nodes are running:
```bash
# List all hardware interfaces
ros2 control list_hardware_interfaces

# Check controller status
ros2 control list_controllers

# View joint states
ros2 topic echo /joint_states
```

### MoveIt Configuration

MoveIt SRDF defines gripper as a separate group:
```xml
<group name="fr3_hand">
  <joint name="fr3_finger_joint1" />
  <joint name="fr3_finger_joint2" />
</group>
```

- **Gazebo**: MoveIt can plan gripper motions via `fr3_gripper_controller`
- **Real Hardware**: Use `MoveGroupInterface` with gripper action server wrapper
- **Fake Hardware**: Gripper planning not available (arm only)

## Summary

| Want to... | Hardware Mode | load_gripper | Controller Method |
|------------|---------------|--------------|-------------------|
| Test arm motion only | Fake | `false` | `fr3_arm_controller` |
| Test with Gazebo gripper | Gazebo | `true` | `fr3_gripper_controller` (JTC) |
| Deploy to real robot | Real | `true` | `franka_gripper` action server |
| Test fake hardware | Fake | **DON'T SET TRUE** | N/A - will fail |

## Component Launch File Warnings

The `controllers.launch.py` component now includes automatic warnings:

```python
# Prints warning to console if:
# use_fake_hardware:=true AND load_gripper:=true AND gazebo:=false
⚠️  WARNING: Gripper controller will FAIL with fake hardware!
```

This helps prevent configuration mistakes during development.

## Related Files

- `franka_description/robots/common/franka_arm.ros2_control.xacro` - Defines when finger joints are exposed
- `lxv_bringup/launch/components/controllers.launch.py` - Controller spawning logic + warnings
- `lxv_bringup/launch/tests/controllers_test.launch.py` - Test launch (defaults to `load_gripper:=false`)
- `lxv_bringup/config/fr3_ros_controllers*.yaml` - Controller configurations per mode
