# Finite State Machine (src/fsm/)

This directory contains FSM (Finite State Machine) implementations for robotic manipulation tasks.

## Files

### `pick_and_place_fsm.cpp`
**Purpose:** Complete implementation of pick-and-place finite state machine

**Implements:** `PickAndPlaceFSM` class with the following phases:
1. **MOVE_TO_START** - Navigate to object location
2. **CLOSE_GRIPPER** - Grasp the object
3. **LIFT** - Lift object off surface
4. **MOVE_INTERMEDIATE** - Navigate to intermediate waypoint (optional)
5. **MOVE_TO_END** - Navigate to destination
6. **OPEN_GRIPPER** - Release the object
7. **DONE** - Task completed successfully
8. **ERROR** - Task failed

**Features:**
- Configurable grip force levels (LOW, NOMINAL, HIGH)
- Multiple motion profiles (GENTLE, MODERATE_ACCELERATION, LATERAL_JERK)
- Optional perturbation modes (NONE, LATERAL_NUDGE)
- Dual gripper control interfaces:
  - MoveIt joint control (Gazebo simulation)
  - Action interface (real hardware / franka_gripper)
- Automatic intermediate waypoint generation
- Error recovery and detailed logging

**Gripper Control:**
- **MoveIt Mode:** Uses joint position targets for gripper fingers
- **Action Mode:** Uses `control_msgs::action::GripperCommand` for real hardware

**Usage:**
```cpp
ExperimentSettings settings;
settings.grip_force = GripForceLevel::NOMINAL;
settings.motion_profile = MotionProfile::MODERATE_ACCELERATION;

PickAndPlaceFSM fsm(arm_mgi, hand_mgi, start_pose, end_pose, node,
                    experiment_num, settings, use_action_gripper, 
                    gripper_action_client);

// Run entire sequence
bool success = fsm.run();

// Or step through manually
while (!fsm.isDone() && !fsm.isError()) {
    fsm.step();
}
```

**Configuration Parameters:**
- `grip_force` - Closing position based on force level:
  - LOW: 0.018 m (10 N effort)
  - NOMINAL: 0.012 m (20 N effort)
  - HIGH: 0.006 m (40 N effort)
- `motion_profile` - Velocity/acceleration scaling:
  - GENTLE: 0.15 vel, 0.15 acc
  - MODERATE: 0.30 vel, 0.45 acc
  - LATERAL_JERK: 0.35 vel, 0.65 acc
- `perturbation` - Applied after grasping:
  - NONE: No perturbation
  - LATERAL_NUDGE: 5-15mm lateral push (2-5 N)

**Dependencies:**
- `rclcpp` & `rclcpp_action` - ROS 2 libraries
- `geometry_msgs` - Pose messages
- `control_msgs` - Gripper action messages
- `moveit_ros_planning_interface` - MoveIt interface
- Utility headers from `../utils/`

**Related Files:**
- Header: `include/my_moveit/pick_and_place_fsm.hpp`

---

## Future FSMs

This directory is designed to host additional FSM implementations such as:
- Assembly task FSM
- Multi-object manipulation FSM
- Bimanual coordination FSM
- Tool usage FSM

Each FSM should follow similar patterns:
- Clear state enumeration
- Transition logic in `step()` method
- Full sequence execution in `run()` method
- Detailed logging and error handling
