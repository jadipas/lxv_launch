# Component Launch Files

Modular launch components for the FR3 robot system. Each component has a single, well-defined responsibility and can be tested independently.

## Component Overview

### 1. `robot_description.launch.py`
**Responsibility:** Publishes `/robot_description` (URDF) via `robot_state_publisher`.

**Key Arguments:**
- `arm_id`: Robot model (fr3, fer)
- `load_gripper`: Include gripper (true/false)
- `gazebo`: Configure URDF for Gazebo simulation
- `use_fake_hardware`: Use fake hardware interface
- `ros2_control`: Enable ros2_control
- `robot_ip`: Real robot IP address
- `use_sim_time`: Use simulation time

**Testing:**
```bash
ros2 launch my_moveit components/robot_description.launch.py

# Verify URDF is published
ros2 topic echo /robot_description -n 1

# Check robot_state_publisher node
ros2 node info /robot_state_publisher
```

---

### 2. `controllers.launch.py`
**Responsibility:** Spawns and activates ros2_control controllers.

**Key Arguments:**
- `arm_id`: Robot model (fr3, fer)
- `load_gripper`: Include gripper controller
- `use_sim_time`: Use simulation time

**Dependencies:**
- Requires `robot_description.launch.py` OR another source of `/robot_description`
- Requires `controller_manager` node (from `ros2_control_node` in robot_description or Gazebo)

**Testing:**
```bash
# Start robot_description with ros2_control enabled
ros2 launch my_moveit components/robot_description.launch.py ros2_control:=true use_fake_hardware:=true

# In another terminal, start controllers
ros2 launch my_moveit components/controllers.launch.py

# Verify controllers are loaded and active
ros2 control list_controllers

# Expected output:
# joint_state_broadcaster[joint_state_broadcaster/JointStateBroadcaster] active
# fr3_arm_controller[joint_trajectory_controller/JointTrajectoryController] active
# fr3_hand_controller[joint_trajectory_controller/JointTrajectoryController] active (if gripper enabled)
```

---

### 3. `gazebo.launch.py`
**Responsibility:** Launches Gazebo simulation, spawns robot, bridges clock.

**Key Arguments:**
- `world`: Gazebo world file (default: empty.sdf)
- `gui`: Show GUI (true) or run headless/server-only (false)
- `pause`: Start simulation paused (true/false)
- `use_sim_time`: Use simulation time (default: true)
- `robot_description_topic`: Topic to read robot description from (default: /robot_description)

**Dependencies:**
- Requires `/robot_description` to be published (by `robot_description.launch.py`)
- Robot should be configured with `gazebo:=true`

**Testing:**
```bash
# Terminal 1: Start robot_description for Gazebo
ros2 launch my_moveit components/robot_description.launch.py gazebo:=true

# Terminal 2: Start Gazebo
ros2 launch my_moveit components/gazebo.launch.py world:=empty.sdf

# Verify Gazebo opened with robot spawned
# Verify clock is being published:
ros2 topic echo /clock -n 1

# Test headless mode:
ros2 launch my_moveit components/gazebo.launch.py gui:=false

# Test paused start:
ros2 launch my_moveit components/gazebo.launch.py pause:=true
```

**Note:** You may see an error about `mock_components/GenericSystem` not being found - this is **expected and normal**. The Franka robot uses `franka_gz_ros2_control/GZSystem` instead, which loads successfully.

---

### 4. `moveit_bringup.launch.py`
**Responsibility:** Launches MoveIt `move_group` node with planning configuration.

**Key Arguments:**
- `arm_id`: Robot model (fr3, fer)
- `use_sim_time`: Use simulation time

**Dependencies:**
- Requires active ros2_control controllers (via `controllers.launch.py`)
- Requires `robot_description_content` and `robot_description_semantic_content` from `robot_description.launch.py`

**Testing:**
```bash
# Full fake hardware stack:
# Terminal 1
ros2 launch my_moveit components/robot_description.launch.py ros2_control:=true use_fake_hardware:=true

# Terminal 2
ros2 launch my_moveit components/controllers.launch.py

# Terminal 3
ros2 launch my_moveit components/moveit_bringup.launch.py use_sim_time:=false

# Verify move_group is running
ros2 node info /move_group

# Check MoveIt topics exist
ros2 topic list | grep move_group
```

---

### 5. `rviz.launch.py`
**Responsibility:** Launches RViz with MoveIt configuration for visualization.

**Key Arguments:**
- `arm_id`: Robot model (fr3, fer)
- `load_gripper`: Include gripper in visualization
- `rviz_config`: Path to RViz config file (default: uses moveit.rviz)
- `use_sim_time`: Use simulation time

**Notes:**
- Can run **standalone** (builds its own minimal robot_description)
- Or with `moveit_bringup.launch.py` (some config duplication, future improvement target)

**Testing:**
```bash
# Standalone (visualization only)
ros2 launch my_moveit components/rviz.launch.py

# Verify RViz opened with robot model
# Check parameters were loaded:
ros2 param get /rviz2 robot_description | head -n 5
ros2 param get /rviz2 robot_description_semantic | head -n 5
```

---

## 6. `rosbag.launch.py`
**Responsibility:** Records ROS 2 topics to bag files with metadata.

**Key Arguments:**
- `arm_id`: Robot model (affects default topic names)
- `load_gripper`: Include gripper controller topics in defaults
- `bag_output_path`: Output directory (default: auto-generated with timestamp)
- `topics`: Pure topic list (overrides defaults when use_default_topics:=false)
- `use_default_topics`: Include FR3 robot topics automatically (true/false)
- `additional_topics`: Extra topics to add to defaults (comma-separated)
- `record_perception`: Enable default camera topics (true/false)
- `perception_topics`: Custom perception topics (comma-separated, overrides defaults)

**Features:**
- Automatic output path generation with timestamps
- Session metadata file (YAML) created on recording finish
- Deduplication of topics
- Support for multi-machine recording (via network discovery)
- Camera/perception topic bundles

**Testing:**
```bash
# Basic FR3 recording (default topics)
ros2 launch my_moveit components/rosbag.launch.py

# Wait a few seconds, then Ctrl-C to stop
# Check output (ROS 2 Jazzy uses .mcap format):
ls ~/my_moveit_bags/  # or $MY_MOVEIT_BAG_DIR

# Verify bag contents:
ros2 bag info ~/my_moveit_bags/<latest_bag_dir>

# Recording with cameras
ros2 launch my_moveit components/rosbag.launch.py record_perception:=true

# Custom topic list
ros2 launch my_moveit components/rosbag.launch.py \
    topics:="/my_topic1,/my_topic2" use_default_topics:=false

# Add extra topics to defaults
ros2 launch my_moveit components/rosbag.launch.py \
    additional_topics:="/tf,/tf_static,/camera/color/image_raw"
```

**Multi-Machine Recording:**
```bash
# On logging machine (different from robot machine)
export ROS_DOMAIN_ID=42  # Match robot machine
export ROS_LOCALHOST_ONLY=0
export MY_MOVEIT_BAG_DIR=/data/rosbags

ros2 launch my_moveit components/rosbag.launch.py \
    record_perception:=true \
    additional_topics:="/tf,/tf_static"

# Topics are discovered over network
# Recording stops with Ctrl-C
```

**Default Topics:**
- When `use_default_topics:=true` (default):
  - `/joint_states`
  - `/<arm_id>_arm_controller/state`
  - `/<arm_id>_gripper_controller/state` (if load_gripper:=true)

- When `record_perception:=true`:
  - `/camera/color/image_raw`
  - `/camera/depth/image_rect_raw`
  - `/camera/color/camera_info`
  - `/camera/depth/camera_info`

**Notes:**
- Metadata file includes all launch arguments and timestamp
- Topics are recorded with native ROS 2 timestamps (good for sync)
- Use `message_filters.ApproximateTimeSynchronizer` for playback sync
- For cross-machine coordination, use manual stop (Ctrl-C) or time-based duration

---

## Common Component Patterns

### Full Simulation Stack
```bash
# Terminal 1: Robot description for Gazebo
ros2 launch my_moveit components/robot_description.launch.py gazebo:=true ros2_control:=true use_fake_hardware:=false

# Terminal 2: Gazebo
ros2 launch my_moveit components/gazebo.launch.py

# Terminal 3: Controllers
ros2 launch my_moveit components/controllers.launch.py use_sim_time:=true

# Terminal 4: MoveIt
ros2 launch my_moveit components/moveit_bringup.launch.py use_sim_time:=true

# Terminal 5: RViz (optional)
ros2 launch my_moveit components/rviz.launch.py use_sim_time:=true
```

### Fake Hardware (No Gazebo)
```bash
# Terminal 1: Robot description with fake hardware
ros2 launch my_moveit components/robot_description.launch.py ros2_control:=true use_fake_hardware:=true

# Terminal 2: Controllers
ros2 launch my_moveit components/controllers.launch.py

# Terminal 3: MoveIt
ros2 launch my_moveit components/moveit_bringup.launch.py use_sim_time:=false

# Terminal 4: RViz
ros2 launch my_moveit components/rviz.launch.py
```

---

## Future Improvements

### 1. DRY MoveIt Configuration
Currently `rviz.launch.py` and `moveit_bringup.launch.py` both independently build:
- `robot_description` (URDF)
- `robot_description_semantic` (SRDF)
- Kinematics, joint limits, OMPL planning config

**Proposed solution:**
- Create a `moveit_config.py` utility or use `MoveItConfigsBuilder`
- Both components import and reuse the same config
- Guarantees RViz and move_group see identical configuration

### 2. Centralized URDF Management
Multiple components build URDFs with potentially different xacro arguments:
- `robot_description.launch.py`
- `moveit_bringup.launch.py`
- `rviz.launch.py`

**Proposed solution:**
- System-level launch files compute `robot_description_content` once
- Pass as argument to all component launches
- Ensures single source of truth for URDF

### 3. Controller Dependency Management
`controllers.launch.py` assumes `controller_manager` exists but doesn't verify.

**Proposed solution:**
- Add readiness checks or event handlers
- Wait for `controller_manager` to be available before spawning controllers
- More robust error handling

---

## Component Testing Checklist

When testing a component in isolation:

- [ ] Component launches without errors
- [ ] All declared arguments work as expected
- [ ] Component's output (nodes/topics/services) appears correctly
- [ ] `ros2 node info` shows correct parameters
- [ ] Component can be cleanly terminated (Ctrl+C)

When testing component integration:

- [ ] Dependencies start in correct order
- [ ] No topic/service namespace conflicts
- [ ] `use_sim_time` propagates correctly throughout stack
- [ ] System behaves correctly when components restart
- [ ] Resource cleanup happens properly on shutdown
