# Utility Functions (src/utils/)

This directory contains implementation files for core utility functions used throughout the package.

## Files

### `string_utils.cpp`
**Purpose:** String conversion and parsing utilities

**Implements:**
- `to_string()` - Convert enums to strings (GripForceLevel, MotionProfile, PerturbationMode)
- `normalize()` - Normalize string input (lowercase, replace spaces/underscores)
- `parseGripForce()` - Parse string to GripForceLevel enum
- `parseMotionProfile()` - Parse string to MotionProfile enum
- `parsePerturbationMode()` - Parse string to PerturbationMode enum

**Used for:** Parameter parsing, logging, configuration

---

### `pose_utils.cpp`
**Purpose:** Pose generation and manipulation

**Implements:**
- `perturbOrientation()` - Add random yaw perturbation to orientation quaternion
- `getRandomSpeedFactors()` - Generate random velocity/acceleration scaling factors
- `createPose()` - Create geometry_msgs::msg::PoseStamped from position and orientation vectors

**Used for:** Pose generation, trajectory creation, randomized experiments

---

### `moveit_helpers.cpp`
**Purpose:** MoveIt planning and execution helpers

**Implements:**
- `planAndExecute()` - Plan and execute motion with custom velocity/acceleration scaling
- `moveToSafePosition()` - Move robot to safe home position (using named target or joint values)

**Used for:** Motion planning, execution, safety operations

---

### `csv_trajectory.cpp`
**Purpose:** CSV trajectory file loading and execution

**Implements:**
- `loadCsvTrajectories()` - Load trajectories from CSV file with optional stride/subsampling
- `executePoseSequence()` - Execute trajectory point-by-point (slow but robust)
- `executeCartesianTrajectory()` - Execute trajectory as smooth cartesian path (fast and smooth)

**CSV Format Expected:**
```csv
trajectory,sample_idx,t,x,y,z,roll,pitch,yaw,qw,qx,qy,qz
```

**Used for:** Trajectory playback, demonstration replay, learned motion execution

---

### `command_estimator.cpp`
**Purpose:** Playback command estimator upstream of MoveIt Servo

**Implements:**
- Reference trajectory resampling and arc-length approximation
- Projection-based progress tracking
- Along-rail and tracking joint jog command synthesis
- Low-pass filtering and slew limiting

**Used for:** Interactive play/pause/reverse playback of MoveIt plans with smooth joint jog output

---

### `gripper_utils.cpp`
**Purpose:** Unified gripper control helpers for Gazebo and Franka hardware

**Implements:**
- Action helpers for Franka gripper (`homing`, `move`, `grasp`)
- Gazebo gripper control via `FollowJointTrajectory`
- Generic `GripperCommand` action wrapper
- `FrankaGripperInterface` to fan out commands to any available backend(s)

**Used for:** Action-based gripper open/close/homing across simulation and real hardware

**Typical usage:**
```cpp
#include "lxv_bringup/gripper_utils.hpp"

lxv_bringup::FrankaGripperParams params;
params.speed = 0.1;
params.force = 20.0;

auto gazebo_client = rclcpp_action::create_client<lxv_bringup::FollowJointTrajectoryAction>(
  node, "/fr3_gripper_controller/follow_joint_trajectory");
auto franka_grasp = rclcpp_action::create_client<lxv_bringup::FrankaGraspAction>(
  node, "franka_gripper/grasp");
auto franka_move = rclcpp_action::create_client<lxv_bringup::FrankaMoveAction>(
  node, "franka_gripper/move");
auto franka_home = rclcpp_action::create_client<lxv_bringup::FrankaHomingAction>(
  node, "franka_gripper/homing");

lxv_bringup::FrankaGripperInterface gripper(
  *node,
  gazebo_client,
  nullptr,  // generic GripperCommand client (optional)
  franka_grasp,
  franka_move,
  franka_home,
  "fr3_finger_joint1",
  true  // broadcast to all available backends
);

gripper.home(params);
gripper.open(0.08, params);
gripper.close(0.02, params, 20.0);
```

**Notes:**
- `open()`/`close()` take **full gripper width** (meters).
- Gazebo `FollowJointTrajectory` expects **finger joint position**, so the helper splits by 2.
- If `broadcast_all` is `true`, commands are sent to all available backends.

---

## Dependencies

All utility files depend on:
- `rclcpp` - ROS 2 C++ client library
- `geometry_msgs` - Pose and transform messages
- `moveit_ros_planning_interface` - MoveIt planning interface

See corresponding header files in `include/lxv_bringup/` for API documentation.

## Integration

These files are compiled into the `lxv_bringup_utils` library, which is automatically linked to all executables in the package. To use in your own code:

```cpp
#include "lxv_bringup/string_utils.hpp"
#include "lxv_bringup/pose_utils.hpp"
#include "lxv_bringup/moveit_helpers.hpp"
#include "lxv_bringup/csv_trajectory.hpp"
#include "lxv_bringup/gripper_utils.hpp"
```
