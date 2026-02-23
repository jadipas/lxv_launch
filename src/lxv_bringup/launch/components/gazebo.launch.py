"""
Gazebo Simulation Component Launch File

Launches Gazebo simulation environment with robot spawning and clock bridge.

DEPENDENCIES:
    - Requires /robot_description topic to be published (e.g., by robot_description.launch.py)
    - Robot should be configured with gazebo:=true for proper simulation

USAGE:
    First start robot_description:
        ros2 launch lxv_bringup robot_description.launch.py gazebo:=true
    
    Then start Gazebo:
        ros2 launch lxv_bringup gazebo.launch.py world:=empty.sdf
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Declare arguments
    declared_arguments = [
        DeclareLaunchArgument(
            'world',
            default_value='empty.sdf',
            description='Gazebo world file'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start Gazebo with GUI (false for headless/server-only)'
        ),
        DeclareLaunchArgument(
            'pause',
            default_value='false',
            description='Start simulation paused'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'robot_description_topic',
            default_value='/robot_description',
            description='Topic name for robot description'
        ),
    ]
    
    # Environment variable for Gazebo resource paths
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.pathsep.join([
            os.path.join(os.path.dirname(get_package_share_directory('franka_description'))),
            os.environ.get('GZ_SIM_RESOURCE_PATH', '')
        ])
    )
    
    # Gazebo simulation launch
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world_arg = LaunchConfiguration('world')
    gui_arg = LaunchConfiguration('gui')
    pause_arg = LaunchConfiguration('pause')
    use_sim_time = LaunchConfiguration('use_sim_time')
    robot_description_topic = LaunchConfiguration('robot_description_topic')
    
    # Build gz_args based on gui and pause settings
    # -r: run simulation (opposite of paused)
    # -s: server-only mode (no GUI)
    gz_args = [
        world_arg,
        PythonExpression(["'' if '", pause_arg, "' == 'true' else ' -r'"]),
        PythonExpression(["' -s' if '", gui_arg, "' == 'false' else ''"])
    ]
    
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': gz_args
        }.items(),
    )
    
    # Spawn robot from robot_description topic
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', robot_description_topic],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )
    
    # Bridge Gazebo clock to ROS 2
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )
    
    return LaunchDescription([
        gz_resource_path,
        *declared_arguments,
        gazebo_launch,
        spawn_robot,
        clock_bridge,
    ])
