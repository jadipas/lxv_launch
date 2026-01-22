# My MoveIt Utility Headers

This directory contains organized utility headers for the my_moveit package. These headers provide reusable functionality for robotics manipulation tasks.

## Header Files

### `experiment_types.hpp`
**Purpose:** Core type definitions for pick-and-place experiments

**Contents:**
- `Phase` enum - FSM states (MOVE_TO_START, CLOSE_GRIPPER, LIFT, etc.)
- `GripForceLevel` enum - Gripper force levels (LOW, NOMINAL, HIGH)
- `MotionProfile` enum - Motion speed profiles (GENTLE, MODERATE_ACCELERATION, LATERAL_JERK)
- `PerturbationMode` enum - Perturbation types (NONE, LATERAL_NUDGE)
- `ExperimentSettings` struct - Configuration for experiments

**Usage:** Include this header when you need to work with experiment configuration types.

---

### `string_utils.hpp`
**Purpose:** String conversion and parsing utilities

**Functions:**
- `to_string(GripForceLevel)` - Convert grip force enum to string
- `to_string(MotionProfile)` - Convert motion profile enum to string
- `to_string(PerturbationMode)` - Convert perturbation mode enum to string
- `normalize(string)` - Normalize string input (lowercase, replace spaces/underscores)
- `parseGripForce(string)` - Parse string to GripForceLevel enum
- `parseMotionProfile(string)` - Parse string to MotionProfile enum
- `parsePerturbationMode(string)` - Parse string to PerturbationMode enum

**Usage:** Include when you need to convert between strings and enum types, especially for parameter parsing.

---

### `pose_utils.hpp`
**Purpose:** Pose generation and manipulation utilities

**Functions:**
- `perturbOrientation(vector<double>, double)` - Add random yaw perturbation to orientation
- `getRandomSpeedFactors(double, double, bool)` - Generate random velocity/acceleration scaling
- `createPose(vector<double>, vector<double>, string, Node)` - Create PoseStamped from position and orientation

**Usage:** Include when creating or manipulating robot poses, especially with random variations.

---

### `moveit_helpers.hpp`
**Purpose:** MoveIt interface helper functions

**Functions:**
- `getOrDeclareParameter<T>(Node, string, T)` - Template function to get or declare ROS parameters
- `planAndExecute(MoveGroupInterface, Node, double, double)` - Plan and execute motion with velocity/acceleration scaling
- `moveToSafePosition(MoveGroupInterface, Node)` - Move robot to a safe home position

**Usage:** Include when working with MoveIt planning and execution tasks.

---

### `csv_trajectory.hpp`
**Purpose:** CSV trajectory loading and execution

**Types:**
- `CsvTrajectory` struct - Container for trajectory ID and pose sequence

**Functions:**
- `loadCsvTrajectories(string, string, Node, int)` - Load trajectories from CSV file with optional stride
- `executePoseSequence(MoveGroupInterface, Node, vector<Pose>, double, double)` - Execute trajectory point-by-point (slow but robust)
- `executeCartesianTrajectory(MoveGroupInterface, Node, vector<Pose>, double, double, double, bool)` - Execute trajectory as smooth cartesian path (fast and smooth)

**CSV Format Expected:**
```
trajectory,sample_idx,t,x,y,z,roll,pitch,yaw,qw,qx,qy,qz
```

**Usage:** Include when loading or executing trajectories from CSV files.

---

### `command_estimator.hpp`
**Purpose:** Real-time command estimator for MoveIt Servo playback control

**Classes:**
- `CommandEstimator` - Deterministic playback controller for joint jog commands

**Features:**
- Projection-based progress tracking on a resampled reference path
- Play/pause/reverse/speed scaling support
- Slew limiting and low-pass filtering for smooth output
- Stale-state and optional servo-halt fault handling

**Usage:** Include when generating joint jog commands for MoveIt Servo based on a planned trajectory.

---

### `pick_and_place_fsm.hpp`
**Purpose:** Finite state machine for pick-and-place operations

**Classes:**
- `PickAndPlaceFSM` - Complete FSM implementation for pick-and-place tasks

**Features:**
- Handles both MoveIt joint control and gripper action interfaces
- Supports configurable grip force, motion profiles, and perturbations
- Automatic intermediate waypoint generation
- Error recovery and logging

**Usage:** Include when implementing pick-and-place operations. Create an FSM instance and call `run()` or step through with `step()`.

---

## Example Usage

```cpp
#include "my_moveit/experiment_types.hpp"
#include "my_moveit/string_utils.hpp"
#include "my_moveit/pose_utils.hpp"
#include "my_moveit/moveit_helpers.hpp"
#include "my_moveit/csv_trajectory.hpp"
#include "my_moveit/command_estimator.hpp"
#include "my_moveit/pick_and_place_fsm.hpp"

// Configure experiment
ExperimentSettings settings;
settings.grip_force = parseGripForce("nominal", logger);
settings.motion_profile = parseMotionProfile("moderate-acceleration", logger);
settings.perturbation = parsePerturbationMode("none", logger);

// Create poses
auto start_pose = createPose({0.4, -0.2, 0.2}, {1.0, 0.0, 0.0, 0.0}, "world", node);
auto end_pose = createPose({0.4, 0.2, 0.2}, {1.0, 0.0, 0.0, 0.0}, "world", node);

// Run pick and place
PickAndPlaceFSM fsm(arm_mgi, hand_mgi, start_pose, end_pose, node, 
                    1, settings, use_action_gripper, gripper_action_client);
fsm.run();

// Or load and execute CSV trajectory
auto trajectories = loadCsvTrajectories("path/to/file.csv", "world", node, 5);
for (const auto& traj : trajectories) {
    executeCartesianTrajectory(arm_mgi, node, traj.poses, 0.3, 0.3);
}
```

## Building

The utility functions are compiled into a library `my_moveit_utils` that is automatically linked to executables in the package. No additional configuration is needed.
