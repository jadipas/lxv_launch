# Launch File Architecture

## Component Diagram

```
┌─────────────────────────────────────────────────────────────────────┐
│                         SYSTEM LAUNCH FILES                         │
│                      (launch/systems/*.launch.py)                   │
│                                                                     │
│  ┌─────────────┐  ┌──────────────────────────┐  ┌──────────────────────────┐  │
│  │ demo.launch │  │ moveit_gazebo_bringup    │  │ moveit_real_bringup       │  │
│  │ .py         │  │ .launch.py               │  │ .launch.py                │  │
│  └─────────────┘  └──────────────────────────┘  └──────────────────────────┘  │
└───────────────────────────────┬─────────────────────────────────────┘
                                │
                                │ includes & composes
                                ▼
┌─────────────────────────────────────────────────────────────────────┐
│                      COMPONENT LAUNCH FILES                         │
│                    (launch/components/*.launch.py)                  │
│                                                                     │
│  ┌──────────────┐  ┌──────────┐  ┌──────────┐  ┌────────────────────┐ │
│  │ robot_       │  │ gazebo   │  │ rviz     │  │ moveit_bringup     │ │
│  │ description  │  │ .launch  │  │ .launch  │  │ .launch.py         │ │
│  │ .launch.py   │  │ .py      │  │ .py      │  │                    │ │
│  └──────────────┘  └──────────┘  └──────────┘  └────────────────────┘ │
│                                                                     │
│  ┌──────────────┐  ┌──────────┐                                    │
│  │ controllers  │  │ rosbag   │                                    │
│  │ .launch.py   │  │ .launch  │                                    │
│  │              │  │ .py      │                                    │
│  └──────────────┘  └──────────┘                                    │
└───────────────────────────────┬─────────────────────────────────────┘
                                │
                                │ launches & configures
                                ▼
┌─────────────────────────────────────────────────────────────────────┐
│                           ROS2 NODES                                │
│                                                                     │
│  ┌──────────────┐  ┌──────────┐  ┌──────────┐  ┌────────────────┐ │
│  │ robot_state_ │  │ gz_sim   │  │ rviz2    │  │ move_group     │ │
│  │ publisher    │  │          │  │          │  │                │ │
│  └──────────────┘  └──────────┘  └──────────┘  └────────────────┘ │
│                                                                     │
│  ┌──────────────┐  ┌──────────┐  ┌──────────┐  ┌────────────────┐ │
│  │ controller_  │  │ spawner  │  │ ros2 bag │  │ application    │ │
│  │ manager      │  │ (various)│  │ record   │  │ nodes          │ │
│  └──────────────┘  └──────────┘  └──────────┘  └────────────────┘ │
└─────────────────────────────────────────────────────────────────────┘
```

## Component Dependencies

```
robot_description.launch.py
    ├─ Outputs: /robot_description topic
    └─ Used by: gazebo, rviz, moveit_bringup, controllers

gazebo.launch.py
    ├─ Requires: /robot_description topic
    ├─ Outputs: simulation environment, /clock topic
    └─ Used by: simulation systems

rviz.launch.py
    ├─ Requires: /robot_description, /joint_states
    └─ Used by: visualization in all systems

moveit_bringup.launch.py
    ├─ Requires: /robot_description, /joint_states, controllers
    ├─ Outputs: /move_group action server
    └─ Used by: planning and execution systems

controllers.launch.py
    ├─ Requires: /robot_description
    ├─ Outputs: /joint_states, controller action servers
    └─ Used by: all systems requiring robot control

rosbag.launch.py
    ├─ Requires: topics from other components
    └─ Used by: data collection systems
```

## Data Flow

```
Hardware/Simulation
         │
         ▼
    Controllers ──────────┐
         │                │
         ▼                ▼
   /joint_states    /controller_states
         │                │
         ├────────────────┴──────────────────┐
         │                                   │
         ▼                                   ▼
  robot_state_publisher              planning_scene_monitor
         │                                   │
         ▼                                   │
       /tf ────────────────┐                │
                           │                │
         ┌─────────────────┴────────────────┘
         │
         ▼
    move_group ──────► trajectory_execution
         │                      │
         ▼                      ▼
    /move_group/result   /controller_action
         │                      │
         ▼                      ▼
   Application Node    Hardware Execution
```

## Launch Sequence (Simulation)

```
1. robot_description.launch.py
   └─ Publishes URDF to /robot_description

2. gazebo.launch.py
   ├─ Reads /robot_description
   ├─ Spawns robot in simulation
   └─ Starts /clock publisher

3. controllers.launch.py
   ├─ Spawns joint_state_broadcaster
   ├─ Spawns arm_controller
   └─ Spawns gripper_controller (if enabled)

4. moveit_bringup.launch.py
   ├─ Starts move_group node
   └─ Connects to controllers

5. rviz.launch.py
   ├─ Reads /robot_description
   └─ Visualizes robot state

6. Application nodes (optional)
   └─ Use /move_group action server
```

## Launch Sequence (Real Hardware)

```
1. robot_description.launch.py
   └─ Publishes URDF to /robot_description

2. controllers.launch.py
   ├─ Starts ros2_control_node (connects to hardware)
   ├─ Spawns franka_robot_state_broadcaster
   ├─ Spawns arm_controller
   └─ Spawns gripper_controller (if enabled)

3. moveit_bringup.launch.py
   ├─ Starts move_group node
   └─ Connects to controllers

4. rviz.launch.py (optional)
   ├─ Reads /robot_description
   └─ Visualizes robot state

5. Application nodes
   └─ Use /move_group action server
```

## Configuration Flow

```
Launch Arguments
    │
    ▼
System Launch File
    │
    ├──► arm_id ────────────────────┬──► All components
    ├──► load_gripper ──────────────┤
    ├──► use_fake_hardware ─────────┤
    ├──► use_sim_time ──────────────┤
    ├──► robot_ip ──────────────────┤
    └──► object_type (app-specific)─┘
         │
         ▼
Component Launch Files
    │
    ├──► robot_description.launch.py ──► URDF generation
    ├──► controllers.launch.py ────────► Controller config selection
    ├──► moveit_bringup.launch.py ─────────────► Planning config
    └──► rviz.launch.py ───────────────► Visualization config
         │
         ▼
    ROS2 Nodes (configured with parameters)
```

## File Organization

```
launch/
├── README.md                           # Main documentation
├── ARCHITECTURE.md                     # This file
│
├── components/                         # Reusable components
│   ├── robot_description.launch.py    # URDF/robot state publisher
│   ├── gazebo.launch.py               # Simulation environment
│   ├── rviz.launch.py                 # Visualization
│   ├── moveit_bringup.launch.py       # Motion planning
│   ├── servo.launch.py                # MoveIt Servo
│   ├── controllers.launch.py          # ros2_control
│   └── rosbag.launch.py               # Data recording
│
└── systems/                            # Complete systems
    ├── demo.launch.py                 # Demo/testing
    ├── moveit_gazebo_bringup.launch.py  # Gazebo + MoveIt
    └── moveit_real_bringup.launch.py    # Real/fake hardware + MoveIt
```

## Benefits of This Architecture

### 1. Modularity
- Each component is independent and reusable
- Easy to swap components (e.g., different planners)
- Test components in isolation

### 2. Maintainability
- Changes to one component don't affect others
- Clear responsibility for each file
- Easier to understand and debug

### 3. Flexibility
- Mix and match components for different use cases
- Add new components without modifying existing ones
- Create custom systems quickly

### 4. Scalability
- Easy to add new features
- Support multiple robot configurations
- Extensible for new hardware/sensors

### 5. Testing
- Unit test individual components
- Integration test system compositions
- Easier to isolate and fix bugs

## Future Extensions

### Planned Components
- `perception.launch.py` - Camera and object detection
- `force_torque.launch.py` - Force/torque sensing
- `multi_robot.launch.py` - Multi-robot coordination
- `planning_pipeline.launch.py` - Switchable planners (OMPL/Pilz/CHOMP)

### Planned Systems
- `calibration.launch.py` - Robot calibration workflow
- `teaching.launch.py` - Teaching/demonstration mode
- `inspection.launch.py` - Visual inspection tasks
- `assembly.launch.py` - Assembly operations

## Design Principles

1. **Single Responsibility**: Each component does one thing well
2. **Composability**: Components can be combined in different ways
3. **Configuration Over Code**: Use parameters for customization
4. **Fail Fast**: Clear error messages when misconfigured
5. **Documentation**: Every component and parameter documented
6. **Consistency**: Standard naming and parameter conventions
7. **Testability**: Components can be tested independently
