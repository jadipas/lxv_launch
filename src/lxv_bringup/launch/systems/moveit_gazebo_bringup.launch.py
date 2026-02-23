"""
MoveIt Gazebo System Launch File

Launches a complete MoveIt + Gazebo simulation environment with RViz visualization.
Composed from modular components in proper dependency order.

Architecture:
    1. robot_description (URDF for Gazebo)
    2. gazebo (simulation environment)
    3. controllers (ros2_control spawners)
    4. moveit_bringup (move_group planning)
    5. rviz (visualization)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition


def generate_launch_description():
    # Declare arguments
    declared_arguments = [
        DeclareLaunchArgument(
            'arm_id',
            default_value='fr3',
            description='Robot arm ID (fer or fr3)'
        ),
        DeclareLaunchArgument(
            'load_gripper',
            default_value='true',
            description='Launch with or without gripper'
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
            'world',
            default_value='empty.sdf',
            description='Gazebo world file'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Show Gazebo GUI'
        ),
    ]
    
    # Get launch configurations
    arm_id = LaunchConfiguration('arm_id')
    load_gripper = LaunchConfiguration('load_gripper')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    
    # Component launches directory
    launch_dir = PathJoinSubstitution([FindPackageShare('lxv_bringup'), 'launch', 'components'])
    
    # 1. Robot description (configured for Gazebo simulation)
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/robot_description.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'use_fake_hardware': 'false',  # Gazebo provides hardware interface
            'gazebo': 'true',  # Configure URDF for Gazebo
            'ros2_control': 'true',  # Enable ros2_control for controllers
            'joint_states_topic': '/joint_states',  # Gazebo publishes to /joint_states
        }.items(),
    )
    
    # 2. Gazebo simulation environment
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/gazebo.launch.py']),
        launch_arguments={
            'world': world,
            'gui': gui,
            'use_sim_time': 'true',  # Always true for Gazebo
        }.items(),
    )
    
    # 3. Controllers (spawned after Gazebo is ready)
    controllers_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/controllers.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'use_fake_hardware': 'false',  # Gazebo controllers
            'gazebo': 'true',
            'use_sim_time': 'true',
            # Controller manager namespace:
            # For ros_gz_sim + gz_ros2_control, the manager is typically at '/controller_manager'.
            # Allow override via arg if needed.
            'controller_manager_name': '/controller_manager',
        }.items(),
    )
    
    # 4. MoveIt move_group (planning and execution)
    # Uses shared robot_description_content from robot_description.launch.py
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/moveit_bringup.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'use_sim_time': 'true',
            'robot_description_content': LaunchConfiguration('robot_description_content'),
            'robot_description_semantic_content': LaunchConfiguration('robot_description_semantic_content'),
        }.items(),
    )
    
    # 5. RViz visualization (optional)
    # Uses shared robot_description_content from robot_description.launch.py
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/rviz.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'rviz_config': rviz_config,
            'use_sim_time': 'true',
            'with_moveit': 'true',
            'robot_description_content': LaunchConfiguration('robot_description_content'),
            'robot_description_semantic_content': LaunchConfiguration('robot_description_semantic_content'),
        }.items(),
        condition=IfCondition(use_rviz),
    )
    
    # Delay controllers until after Gazebo controller_manager is ready
    # Gazebo needs ~5-8s to fully initialize controller_manager
    controllers_delayed = TimerAction(period=8.0, actions=[controllers_launch])
    # Start MoveIt after controllers are active and publishing joint states
    # Controllers need ~3-5s to spawn and activate
    moveit_delayed = TimerAction(period=13.0, actions=[moveit_launch])
    # RViz after MoveIt to ensure move_group is ready
    rviz_delayed = TimerAction(period=15.0, actions=[rviz_launch])

    # Static TF to connect Gazebo 'world' to robot base to avoid TF tree split
    # Base link follows FR3 convention 'fr3_link0'
    from launch_ros.actions import Node as RosNode
    static_tf_world_to_base = RosNode(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_world_to_base',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'fr3_link0'],
        condition=IfCondition('true'),
    )

    return LaunchDescription([
        *declared_arguments,
        robot_description_launch,
        gazebo_launch,
        static_tf_world_to_base,
        controllers_delayed,
        moveit_delayed,
        rviz_delayed,
    ])
