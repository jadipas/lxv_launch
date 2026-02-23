"""
Demo System Launch File

Launches a complete MoveIt demo environment with RViz.
Suitable for testing and development without application nodes.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
            'use_fake_hardware',
            default_value='true',
            description='Use fake hardware'
        ),
        DeclareLaunchArgument(
            'use_gazebo',
            default_value='false',
            description='Use Gazebo simulation'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz'
        ),
    ]
    
    # Get launch configurations
    arm_id = LaunchConfiguration('arm_id')
    load_gripper = LaunchConfiguration('load_gripper')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    use_gazebo = LaunchConfiguration('use_gazebo')
    use_rviz = LaunchConfiguration('use_rviz')
    use_sim_time = LaunchConfiguration('use_gazebo')  # Use sim time if Gazebo
    
    # Component launches
    launch_dir = PathJoinSubstitution([FindPackageShare('lxv_bringup'), 'launch', 'components'])
    
    # Robot description
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/robot_description.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'gazebo': use_gazebo,
        }.items(),
    )
    
    # Gazebo (optional)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/gazebo.launch.py']),
        condition=IfCondition(use_gazebo),
    )
    
    # Controllers
    controllers_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/controllers.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'gazebo': use_gazebo,
        }.items(),
    )
    
    # MoveIt
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/moveit_bringup.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'use_sim_time': use_sim_time,
        }.items(),
    )
    
    # RViz (optional)
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_dir, '/rviz.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'use_sim_time': use_sim_time,
        }.items(),
        condition=IfCondition(use_rviz),
    )
    
    return LaunchDescription([
        *declared_arguments,
        robot_description_launch,
        gazebo_launch,
        controllers_launch,
        moveit_launch,
        rviz_launch,
    ])
