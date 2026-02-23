"""
MoveIt Real + Servo Bringup Launch File

Launches the standard MoveIt real (or fake hardware) bringup, then starts
MoveIt Servo using the shared robot_description and SRDF exported by the bringup.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('arm_id', default_value='fr3', description='Robot arm ID (fer or fr3)'),
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.123',
                              description='Hostname or IP address of the robot (real hardware only)'),
        DeclareLaunchArgument('load_gripper', default_value='true', description='Launch with or without gripper'),
        DeclareLaunchArgument('use_fake_hardware', default_value='true',
                              description='Use fake hardware (true) or connect to real robot (false)'),
        DeclareLaunchArgument('fake_sensor_commands', default_value='false',
                              description='Fake sensor commands (only valid when use_fake_hardware is true)'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Launch RViz for visualization'),
        DeclareLaunchArgument('rviz_config', default_value='', description='Custom RViz config file'),
        DeclareLaunchArgument('joint_states_topic', default_value='/joint_states',
                              description='Joint states topic for robot_state_publisher / Servo'),
        DeclareLaunchArgument('arm_group', default_value='fr3_arm', description='MoveIt planning group name'),
        DeclareLaunchArgument('servo_config', default_value='', description='Servo YAML override (optional)'),
        DeclareLaunchArgument('enable_servo', default_value='true', description='Launch MoveIt Servo'),
    ]

    arm_id = LaunchConfiguration('arm_id')
    robot_ip = LaunchConfiguration('robot_ip')
    load_gripper = LaunchConfiguration('load_gripper')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    fake_sensor_commands = LaunchConfiguration('fake_sensor_commands')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    joint_states_topic = LaunchConfiguration('joint_states_topic')
    arm_group = LaunchConfiguration('arm_group')
    servo_config = LaunchConfiguration('servo_config')
    enable_servo = LaunchConfiguration('enable_servo')

    systems_dir = PathJoinSubstitution([FindPackageShare('lxv_bringup'), 'launch', 'systems'])
    components_dir = PathJoinSubstitution([FindPackageShare('lxv_bringup'), 'launch', 'components'])

    moveit_real = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([systems_dir, '/moveit_real_bringup.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'robot_ip': robot_ip,
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'fake_sensor_commands': fake_sensor_commands,
            'use_rviz': use_rviz,
            'rviz_config': rviz_config,
            'joint_states_topic': joint_states_topic,
        }.items(),
    )

    robot_description_content = LaunchConfiguration('robot_description_content')
    robot_description_semantic_content = LaunchConfiguration('robot_description_semantic_content')

    servo_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([components_dir, '/servo.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'arm_group': arm_group,
            'use_sim_time': 'false',
            'joint_topic': joint_states_topic,
            'servo_config': servo_config,
            'robot_description_content': robot_description_content,
            'robot_description_semantic_content': robot_description_semantic_content,
        }.items(),
        condition=IfCondition(enable_servo),
    )

    # moveit_real_bringup timers: controllers ~3s, move_group ~6s, RViz ~8s
    servo_delayed = TimerAction(period=9.0, actions=[servo_node])

    return LaunchDescription([
        *declared_arguments,
        moveit_real,
        servo_delayed,
    ])
