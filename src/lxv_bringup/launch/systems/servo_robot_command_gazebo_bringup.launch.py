"""
Servo Robot Command Gazebo Bringup Launch File

Launches MoveIt Gazebo bringup, then MoveIt Servo, then robot_command_node
with an optional UI for publishing /robot_command messages.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('arm_id', default_value='fr3', description='Robot arm ID'),
        DeclareLaunchArgument('load_gripper', default_value='true', description='Include gripper'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Launch RViz'),
        DeclareLaunchArgument('rviz_config', default_value='', description='Custom RViz config'),
        DeclareLaunchArgument('world', default_value='empty.sdf', description='Gazebo world file'),
        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo GUI'),
        DeclareLaunchArgument('servo_config', default_value='', description='Servo YAML override (optional)'),
        DeclareLaunchArgument('arm_group', default_value='fr3_arm', description='MoveIt arm group'),
        DeclareLaunchArgument('command_topic', default_value='/robot_command', description='Command input topic'),
        DeclareLaunchArgument('twist_topic', default_value='/servo_node/delta_twist_cmds', description='Servo twist topic'),
        DeclareLaunchArgument('command_frame', default_value='auto',
                              description='Twist command frame (auto: fr3_hand if load_gripper else fr3_link8)'),
        DeclareLaunchArgument('publish_rate', default_value='50.0', description='Command publish rate (Hz)'),
        DeclareLaunchArgument('linear_speed', default_value='0.1', description='Linear speed (m/s)'),
        DeclareLaunchArgument('vertical_speed', default_value='0.1', description='Vertical speed (m/s)'),
        DeclareLaunchArgument('angular_speed', default_value='0.5', description='Angular speed (rad/s)'),
        DeclareLaunchArgument('command_timeout', default_value='0.5', description='Command timeout (s)'),
        DeclareLaunchArgument('require_manual_mode', default_value='false',
                              description='Require /task_state/mode == manual before accepting commands'),
        DeclareLaunchArgument('set_servo_command_type', default_value='true', description='Switch Servo to TWIST'),
        DeclareLaunchArgument('auto_start_servo', default_value='false', description='Call /servo_node/start_servo'),
        DeclareLaunchArgument('launch_ui', default_value='true', description='Launch robot command UI'),
        DeclareLaunchArgument('ui_repeat_rate', default_value='10.0', description='UI publish rate (Hz)'),
        DeclareLaunchArgument('servo_command_service', default_value='/servo_node/switch_command_type',
                              description='Servo command type service'),
        DeclareLaunchArgument('start_servo_service', default_value='/servo_node/start_servo',
                              description='Servo start service'),
    ]

    arm_id = LaunchConfiguration('arm_id')
    load_gripper = LaunchConfiguration('load_gripper')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    servo_config = LaunchConfiguration('servo_config')
    arm_group = LaunchConfiguration('arm_group')

    command_topic = LaunchConfiguration('command_topic')
    twist_topic = LaunchConfiguration('twist_topic')
    command_frame = LaunchConfiguration('command_frame')
    publish_rate = LaunchConfiguration('publish_rate')
    linear_speed = LaunchConfiguration('linear_speed')
    vertical_speed = LaunchConfiguration('vertical_speed')
    angular_speed = LaunchConfiguration('angular_speed')
    command_timeout = LaunchConfiguration('command_timeout')
    require_manual_mode = LaunchConfiguration('require_manual_mode')
    set_servo_command_type = LaunchConfiguration('set_servo_command_type')
    auto_start_servo = LaunchConfiguration('auto_start_servo')
    launch_ui = LaunchConfiguration('launch_ui')
    ui_repeat_rate = LaunchConfiguration('ui_repeat_rate')
    servo_command_service = LaunchConfiguration('servo_command_service')
    start_servo_service = LaunchConfiguration('start_servo_service')

    effective_command_frame = PythonExpression([
        "'", command_frame, "' if '", command_frame, "' not in ('', 'auto') else ('fr3_hand' if '",
        load_gripper, "' == 'true' else 'fr3_link8')"
    ])

    systems_dir = PathJoinSubstitution([FindPackageShare('lxv_bringup'), 'launch', 'systems'])
    components_dir = PathJoinSubstitution([FindPackageShare('lxv_bringup'), 'launch', 'components'])

    moveit_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([systems_dir, '/moveit_gazebo_bringup.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'use_rviz': use_rviz,
            'rviz_config': rviz_config,
            'world': world,
            'gui': gui,
        }.items(),
    )

    robot_description_content = LaunchConfiguration('robot_description_content')
    robot_description_semantic_content = LaunchConfiguration('robot_description_semantic_content')

    servo_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([components_dir, '/servo.launch.py']),
        launch_arguments={
            'arm_id': arm_id,
            'arm_group': arm_group,
            'use_sim_time': 'true',
            'joint_topic': '/joint_states',
            'servo_config': servo_config,
            'robot_description_content': robot_description_content,
            'robot_description_semantic_content': robot_description_semantic_content,
        }.items(),
    )

    robot_command_node = Node(
        package='lxv_bringup',
        executable='robot_command_node',
        name='robot_command_node',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'command_topic': command_topic},
            {'twist_topic': twist_topic},
            {'command_frame': effective_command_frame},
            {'publish_rate': ParameterValue(publish_rate, value_type=float)},
            {'linear_speed': ParameterValue(linear_speed, value_type=float)},
            {'vertical_speed': ParameterValue(vertical_speed, value_type=float)},
            {'angular_speed': ParameterValue(angular_speed, value_type=float)},
            {'command_timeout': ParameterValue(command_timeout, value_type=float)},
            {'require_manual_mode': ParameterValue(require_manual_mode, value_type=bool)},
            {'set_servo_command_type': ParameterValue(set_servo_command_type, value_type=bool)},
            {'auto_start_servo': ParameterValue(auto_start_servo, value_type=bool)},
            {'servo_command_service': servo_command_service},
            {'start_servo_service': start_servo_service},
        ],
    )

    command_ui = Node(
        package='lxv_bringup',
        executable='robot_command_ui.py',
        name='robot_command_ui',
        output='screen',
        parameters=[
            {'command_topic': command_topic},
            {'repeat_rate': ParameterValue(ui_repeat_rate, value_type=float)},
        ],
        condition=IfCondition(launch_ui),
    )

    servo_delayed = TimerAction(period=17.0, actions=[servo_node])
    command_delayed = TimerAction(period=18.0, actions=[robot_command_node])
    ui_delayed = TimerAction(period=19.0, actions=[command_ui])

    return LaunchDescription([
        *declared_arguments,
        moveit_gazebo,
        servo_delayed,
        command_delayed,
        ui_delayed,
    ])
