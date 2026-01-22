# Launch Files Organization

This directory contains modular launch files for the my_moveit package.

## Directory Structure

```
launch/
├── README.md                    # This file
├── components/                  # Modular component launch files
│   ├── gazebo.launch.py        # Gazebo simulation environment
│   ├── rviz.launch.py          # RViz visualization
│   ├── moveit_bringup.launch.py  # MoveIt configuration and move_group
│   ├── servo.launch.py         # MoveIt Servo node
│   ├── robot_description.launch.py  # Robot state publisher and URDF
│   ├── controllers.launch.py   # ROS2 controllers
│   └── rosbag.launch.py        # Data recording
└── systems/                     # Complete system launch files
    ├── moveit_gazebo_bringup.launch.py  # Gazebo + MoveIt + controllers
    ├── moveit_real_bringup.launch.py    # Real/fake hardware + MoveIt + controllers
    └── demo.launch.py          # Demo/testing environment

```

## Design Philosophy

### Modular Components
Each component launch file is responsible for launching a single subsystem:
- **Gazebo**: Simulation environment and world
- **RViz**: Visualization and interactive markers
- **MoveIt**: Motion planning and move_group node
- **Robot Description**: URDF/robot state publisher
- **Controllers**: ros2_control and controller spawning
- **Rosbag**: Data recording and session management

### System Compositions
System launch files compose multiple components to create complete workflows:
- Include only the components needed for the specific use case
- Pass parameters between components consistently
- Enable/disable features via launch arguments

## Usage

### Launch a Complete System
```bash
# Gazebo simulation
ros2 launch my_moveit systems/moveit_gazebo_bringup.launch.py

# Real or fake hardware (default: fake)
ros2 launch my_moveit systems/moveit_real_bringup.launch.py use_fake_hardware:=true

# Demo environment (no application nodes)
ros2 launch my_moveit systems/demo.launch.py
```

### Launch Individual Components (for development/testing)
```bash
# Launch only RViz
ros2 launch my_moveit components/rviz.launch.py

# Launch Gazebo with robot
ros2 launch my_moveit components/gazebo.launch.py arm_id:=fr3

# Launch MoveIt planning stack
ros2 launch my_moveit components/moveit_bringup.launch.py

# Launch MoveIt Servo
ros2 launch my_moveit components/servo.launch.py
```

### Common Launch Arguments

#### Robot Configuration
- `arm_id`: Robot arm ID (`fr3` or `fer`) [default: `fr3`]
- `robot_ip`: IP address of the robot [default: `192.168.0.201`]
- `load_gripper`: Enable gripper (`true`/`false`) [default: `true`]

#### Hardware/Simulation
- `use_fake_hardware`: Use fake hardware/simulation (`true`/`false`) [default: `true`]
- `fake_sensor_commands`: Fake sensor commands in simulation [default: `false`]

#### Visualization
- `use_rviz`: Launch RViz [default: `true`]
- `rviz_config`: Path to RViz config file

#### Data Recording
- `record_bag`: Enable rosbag recording [default: `true`]
- `bag_topics`: List of topics to record

## Adding New Components

When adding a new component:

1. Create a new file in `components/` (e.g., `components/camera.launch.py`)
2. Follow the single-responsibility principle
3. Accept standard parameters (arm_id, use_sim_time, etc.)
4. Document the component in this README
5. Update system launch files to include the new component

### Component Template

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Declare arguments
    arg_name = DeclareLaunchArgument(
        'arg_name',
        default_value='default',
        description='Argument description'
    )
    
    # Define nodes
    component_node = Node(
        package='package_name',
        executable='executable_name',
        parameters=[{'param': LaunchConfiguration('arg_name')}],
        output='screen'
    )
    
    return LaunchDescription([
        arg_name,
        component_node
    ])
```

## Testing Strategy

### Unit Testing (Individual Components)
```bash
# Test each component in isolation
ros2 launch my_moveit components/gazebo.launch.py
ros2 launch my_moveit components/rviz.launch.py
ros2 launch my_moveit components/moveit_bringup.launch.py
```

### Integration Testing (System Level)
```bash
# Test complete systems
ros2 launch my_moveit systems/moveit_gazebo_bringup.launch.py
ros2 launch my_moveit systems/moveit_real_bringup.launch.py use_fake_hardware:=true
```

## Future Enhancements

Planned modular components:
- [ ] Perception pipeline (cameras, object detection)
- [ ] Multi-robot coordination
- [ ] Different planning pipelines (OMPL, Pilz, CHOMP)
- [ ] Custom trajectory execution monitoring
- [ ] Force/torque sensing integration
- [ ] Vision-based manipulation components

## Troubleshooting

### Component Not Launching
1. Check that all required packages are built: `colcon build`
2. Source the workspace: `source install/setup.bash`
3. Verify launch arguments are correctly passed
4. Check log files in `~/.ros/log/`

### Parameter Conflicts
- Each component should have clear parameter namespacing
- Use `rosparam list` to debug parameter issues
- Check for duplicate parameter declarations

### Missing Dependencies
- Run `rosdep install --from-paths src --ignore-src -r -y`
- Verify all packages are installed: `ros2 pkg list | grep <package>`

## Contributing

When modifying launch files:
1. Keep components focused and single-purpose
2. Document all launch arguments
3. Test in both simulation and hardware modes
4. Update this README with any structural changes
5. Use meaningful names for files and arguments
