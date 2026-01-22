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

## Dependencies

All utility files depend on:
- `rclcpp` - ROS 2 C++ client library
- `geometry_msgs` - Pose and transform messages
- `moveit_ros_planning_interface` - MoveIt planning interface

See corresponding header files in `include/my_moveit/` for API documentation.

## Integration

These files are compiled into the `my_moveit_utils` library, which is automatically linked to all executables in the package. To use in your own code:

```cpp
#include "my_moveit/string_utils.hpp"
#include "my_moveit/pose_utils.hpp"
#include "my_moveit/moveit_helpers.hpp"
#include "my_moveit/csv_trajectory.hpp"
```
