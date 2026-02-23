"""
Robot Description Component Launch File

Launches robot_state_publisher with URDF configuration.
Handles both simulation and real hardware modes.

Dependencies:
    - franka_description package (provides robot xacro files)

Outputs:
    - /robot_description topic (URDF content)
    - /tf and /tf_static (from robot_state_publisher)
    - Sets LaunchConfiguration 'robot_description_content' for reuse by other components

Notes:
    - Real hardware: joint_states remapped to /franka/joint_states (default for franka_ros2)
    - Fake hardware: uses /joint_states directly
    - SRDF (semantic description) is handled by moveit_bringup.launch.py component
    - The computed robot_description is available for controllers via SetLaunchConfiguration
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition, UnlessCondition
from ament_index_python.packages import get_package_share_directory


def generate_robot_description_nodes(context, *args, **kwargs):
    """Generate robot description nodes based on launch configuration."""
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    joint_states_topic = LaunchConfiguration('joint_states_topic')
    
    joint_states_topic_str = context.perform_substitution(joint_states_topic)
    
    # Get the robot_description_content passed from parent
    robot_description_content = kwargs['robot_description_content']
    
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }
    
    # Robot state publisher for fake hardware (uses default /joint_states topic)
    robot_state_publisher_fake = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[robot_description],
        condition=IfCondition(use_fake_hardware),
    )
    
    # Robot state publisher for real hardware
    # Remaps joint_states to the topic published by franka_ros2 driver
    # Default is /franka/joint_states, but configurable via launch arg
    robot_state_publisher_real = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[robot_description],
        remappings=[('joint_states', joint_states_topic_str)],
        condition=UnlessCondition(use_fake_hardware),
    )
    
    return [robot_state_publisher_fake, robot_state_publisher_real]


def generate_launch_description():
    # Declare arguments
    declared_arguments = [
        DeclareLaunchArgument(
            'arm_id',
            default_value='fr3',
            description='Robot arm ID (fer or fr3)'
        ),
        DeclareLaunchArgument(
            'robot_ip',
            default_value='192.168.1.123',
            description='Hostname or IP address of the robot'
        ),
        DeclareLaunchArgument(
            'load_gripper',
            default_value='true',
            description='Launch with or without gripper'
        ),
        DeclareLaunchArgument(
            'use_fake_hardware',
            default_value='true',
            description='Use fake hardware'
        ),
        DeclareLaunchArgument(
            'fake_sensor_commands',
            default_value='false',
            description='Fake sensor commands (only valid when use_fake_hardware is true)'
        ),
        DeclareLaunchArgument(
            'gazebo',
            default_value='false',
            description='Configure URDF for Gazebo simulation'
        ),
        DeclareLaunchArgument(
            'joint_states_topic',
            default_value='/franka/joint_states',
            description='Joint states topic for real hardware (default: /franka/joint_states from franka_ros2)'
        ),
    ]
    
    # Build robot_description_content at top level so it can be reused
    # This approach allows the same URDF to be used by both robot_state_publisher
    # and ros2_control_node without re-computing
    arm_id = LaunchConfiguration('arm_id')
    robot_ip = LaunchConfiguration('robot_ip')
    load_gripper = LaunchConfiguration('load_gripper')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    fake_sensor_commands = LaunchConfiguration('fake_sensor_commands')
    gazebo = LaunchConfiguration('gazebo')
    
    # Generate robot URDF via xacro using PathJoinSubstitution for better portability
    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([
            FindPackageShare('franka_description'),
            'robots',
            arm_id,
            [arm_id, '.urdf.xacro']
        ]),
        ' hand:=', load_gripper,
        ' gazebo:=', gazebo,
        ' robot_ip:=', robot_ip,
        ' use_fake_hardware:=', use_fake_hardware,
        ' fake_sensor_commands:=', fake_sensor_commands,
        ' ros2_control:=true',
        ' moveit_gazebo:=', gazebo
    ])
    
    # Export robot_description_content as LaunchConfiguration for downstream reuse
    set_robot_description = SetLaunchConfiguration(
        name='robot_description_content',
        value=robot_description_content
    )
    
    # Generate SRDF semantic description via xacro.
    # Gazebo URDF root is <arm_id>_link0, so use Gazebo-specific SRDF in simulation mode.
    # Real/fake-hardware mode uses the vendor SRDF with virtual joint attached to 'base'.
    robot_description_semantic_content_real = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([
            FindPackageShare('franka_description'),
            'robots',
            arm_id,
            [arm_id, '.srdf.xacro']
        ]),
        ' hand:=', load_gripper,
        ' arm_id:=', arm_id
    ])

    robot_description_semantic_content_gazebo = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([
            FindPackageShare('lxv_bringup'),
            'srdf',
            'franka_arm_gazebo.srdf.xacro'
        ]),
        ' hand:=', load_gripper,
        ' arm_id:=', arm_id
    ])

    # Export SRDF as LaunchConfiguration for downstream reuse.
    set_robot_description_semantic_real = SetLaunchConfiguration(
        name='robot_description_semantic_content',
        value=robot_description_semantic_content_real,
        condition=UnlessCondition(gazebo)
    )

    set_robot_description_semantic_gazebo = SetLaunchConfiguration(
        name='robot_description_semantic_content',
        value=robot_description_semantic_content_gazebo,
        condition=IfCondition(gazebo)
    )
    
    # Generate nodes
    robot_description_nodes = OpaqueFunction(
        function=generate_robot_description_nodes,
        kwargs={'robot_description_content': robot_description_content}
    )
    
    return LaunchDescription(
        declared_arguments + [
            set_robot_description,
            set_robot_description_semantic_real,
            set_robot_description_semantic_gazebo,
            robot_description_nodes
        ]
    )
