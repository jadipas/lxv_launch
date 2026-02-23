"""
MoveIt Real Robot Bringup Launch File

Launches a complete MoveIt environment for real or fake hardware (no Gazebo).
Supports local testing with fake hardware before connecting to actual robot.

Architecture:
    1. robot_description (URDF for real/fake hardware)
    2. controllers (ros2_control spawners with fake or real hardware)
    3. moveit_bringup (move_group planning)
    4. rviz (visualization)
    5. franka_gripper (optional, real hardware only)

Usage:
    Fake hardware (local testing):
        ros2 launch lxv_bringup systems/moveit_real_bringup.launch.py use_fake_hardware:=true
    
    Real hardware:
        ros2 launch lxv_bringup systems/moveit_real_bringup.launch.py use_fake_hardware:=false robot_ip:=192.168.0.201
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node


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
            description='Hostname or IP address of the robot (real hardware only)'
        ),
        DeclareLaunchArgument(
            'load_gripper',
            default_value='true',
            description='Launch with or without gripper'
        ),
        DeclareLaunchArgument(
            'use_fake_hardware',
            default_value='true',
            description='Use fake hardware for local testing (true) or connect to real robot (false)'
        ),
        DeclareLaunchArgument(
            'fake_sensor_commands',
            default_value='false',
            description='Fake sensor commands (only valid when use_fake_hardware is true)'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz for visualization'
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value='',
            description='Custom RViz config file (otherwise use default)'
        ),
        DeclareLaunchArgument(
            'joint_states_topic',
            default_value='/joint_states',
            description='Joint states topic for robot_state_publisher'
        ),
        DeclareLaunchArgument(
            'gripper_joint_state_topic',
            default_value='/franka_gripper/joint_states',
            description='Franka gripper joint states topic (real hardware)'
        ),
        DeclareLaunchArgument(
            'enable_gripper_joint_state_relay',
            default_value='true',
            description='Relay gripper joint states into joint_states for MoveIt'
        ),
    ]
    
    # Get launch configurations
    arm_id = LaunchConfiguration('arm_id')
    robot_ip = LaunchConfiguration('robot_ip')
    load_gripper = LaunchConfiguration('load_gripper')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    fake_sensor_commands = LaunchConfiguration('fake_sensor_commands')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    joint_states_topic = LaunchConfiguration('joint_states_topic')
    gripper_joint_state_topic = LaunchConfiguration('gripper_joint_state_topic')
    enable_gripper_joint_state_relay = LaunchConfiguration('enable_gripper_joint_state_relay')
    
    # Component launches directory
    launch_dir = PathJoinSubstitution([FindPackageShare('lxv_bringup'), 'launch', 'components'])
    
    # 1. Robot description (configured for real or fake hardware)
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/robot_description.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'robot_ip': robot_ip,
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'fake_sensor_commands': fake_sensor_commands,
            'gazebo': 'false',  # Not using Gazebo
            'joint_states_topic': joint_states_topic,
        }.items(),
    )
    
    # 2. Controllers (spawned after ros2_control node is ready)
    # Note: Pass arm_id so controller cleanup script can target the right controllers
    controllers_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/controllers.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'gazebo': 'false',
            'use_sim_time': 'false',
            'controller_manager_name': '/controller_manager',
            'robot_description_content': LaunchConfiguration('robot_description_content'),
        }.items(),
    )
    
    # 3. MoveIt move_group (planning and execution)
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/moveit_bringup.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'use_sim_time': 'false',
            'robot_description_content': LaunchConfiguration('robot_description_content'),
            'robot_description_semantic_content': LaunchConfiguration('robot_description_semantic_content'),
        }.items(),
    )
    
    # 4. RViz visualization (optional)
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/rviz.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'rviz_config': rviz_config,
            'use_sim_time': 'false',
            'with_moveit': 'true',
            'robot_description_content': LaunchConfiguration('robot_description_content'),
            'robot_description_semantic_content': LaunchConfiguration('robot_description_semantic_content'),
        }.items(),
        condition=IfCondition(use_rviz),
    )
    
    # 5. Franka gripper action server (real hardware only)
    # Note: Fake hardware uses ros2_control gripper controller instead
    gripper_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('franka_gripper'), 'launch', 'gripper.launch.py'])
        ]),
        launch_arguments={
            'robot_ip': robot_ip,
            'arm_id': arm_id,
            'use_fake_hardware': 'false',
            'namespace': '',  # No namespace - nodes at root level
        }.items(),
        condition=IfCondition(PythonExpression([
            "'", load_gripper, "' == 'true' and '", use_fake_hardware, "' == 'false'"
        ])),
    )

    gripper_joint_state_relay = Node(
        package='topic_tools',
        executable='relay',
        name='gripper_joint_states_relay',
        output='screen',
        arguments=[gripper_joint_state_topic, joint_states_topic],
        condition=IfCondition(PythonExpression([
            "'", enable_gripper_joint_state_relay, "' == 'true' and '",
            load_gripper, "' == 'true' and '", use_fake_hardware, "' == 'false'"
        ])),
    )

    
    # Timing adjustments for startup sequence
    # For fake hardware: ros2_control node starts immediately, controllers spawn after ~2s
    # For real hardware: controllers spawn after franka hardware interface is ready (~3-5s)
    controllers_delayed = TimerAction(
        period=3.0,  # Shorter than Gazebo since no simulator startup
        actions=[controllers_launch]
    )
    
    moveit_delayed = TimerAction(
        period=6.0,  # Start MoveIt after controllers are active
        actions=[moveit_launch]
    )
    
    rviz_delayed = TimerAction(
        period=8.0,  # RViz after MoveIt is ready
        actions=[rviz_launch]
    )
    
    # Static TF to connect 'world' to robot base
    # CRITICAL: Must match URDF root frame name ('base' from franka_fr3_moveit_config vendor)
    # NOT 'fr3_link0' which is the child of 'base' in the URDF
    static_tf_world_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_world_to_base',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'base'],
    )

    return LaunchDescription([
        *declared_arguments,
        robot_description_launch,
        static_tf_world_to_base,
        controllers_delayed,
        moveit_delayed,
        rviz_delayed,
        gripper_launch,
        gripper_joint_state_relay,
    ])
