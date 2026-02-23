"""
FSM Gazebo Bringup Launch File

Launches MoveIt Gazebo bringup, then the task_state_machine_node and
motion_executor_node for pick-and-handover FSM testing in simulation.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.conditions import IfCondition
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
        DeclareLaunchArgument('enable_servo', default_value='true', description='Launch MoveIt Servo'),
        DeclareLaunchArgument('arm_group', default_value='fr3_arm', description='MoveIt arm group'),
        DeclareLaunchArgument('eef_link', default_value='fr3_hand', description='End-effector link'),
        DeclareLaunchArgument('world_frame', default_value='world', description='World frame'),
        DeclareLaunchArgument('reference_frame', default_value='world', description='MoveIt reference frame'),
        DeclareLaunchArgument('velocity_scaling', default_value='0.5', description='MoveIt velocity scaling'),
        DeclareLaunchArgument('acceleration_scaling', default_value='0.5', description='MoveIt acceleration scaling'),
        DeclareLaunchArgument('planning_time', default_value='5.0', description='MoveIt planning time'),
        DeclareLaunchArgument('num_planning_attempts', default_value='2', description='Planning attempts'),
        DeclareLaunchArgument('allow_replanning', default_value='true', description='Allow replanning'),
        DeclareLaunchArgument('failure_to_manual', default_value='true', description='Send FSM to manual on failure'),
        DeclareLaunchArgument('enable_robot_command', default_value='true',
                              description='Launch robot_command_node for manual control'),
        DeclareLaunchArgument('command_topic', default_value='/robot_command', description='Robot command topic'),
        DeclareLaunchArgument('twist_topic', default_value='/servo_node/delta_twist_cmds',
                              description='Servo twist command topic'),
        DeclareLaunchArgument('command_frame', default_value='auto',
                              description='Twist command frame (auto: fr3_hand if load_gripper else fr3_link8)'),
        DeclareLaunchArgument('command_publish_rate', default_value='50.0', description='Command publish rate (Hz)'),
        DeclareLaunchArgument('command_linear_speed', default_value='0.15', description='Linear speed (m/s)'),
        DeclareLaunchArgument('command_vertical_speed', default_value='0.15', description='Vertical speed (m/s)'),
        DeclareLaunchArgument('command_angular_speed', default_value='0.8', description='Angular speed (rad/s)'),
        DeclareLaunchArgument('command_timeout', default_value='0.5', description='Command timeout (s)'),
        DeclareLaunchArgument('command_set_servo_command_type', default_value='true',
                              description='Switch Servo to TWIST for command node'),
        DeclareLaunchArgument('command_auto_start_servo', default_value='false',
                              description='Call /servo_node/start_servo at command node startup'),
        DeclareLaunchArgument('command_require_start_servo', default_value='false',
                              description='Abort if Servo start service is unavailable'),
        DeclareLaunchArgument('command_require_manual_mode', default_value='true',
                              description='Accept commands only in manual mode'),
        DeclareLaunchArgument('launch_command_ui', default_value='false', description='Launch robot command UI'),
        DeclareLaunchArgument('command_ui_repeat_rate', default_value='10.0',
                              description='Robot command UI publish rate (Hz)'),
        DeclareLaunchArgument('servo_command_service', default_value='/servo_node/switch_command_type',
                              description='Servo command type service'),
        DeclareLaunchArgument('gripper_home_on_start', default_value='false',
                              description='Home gripper when motion_executor starts'),
        DeclareLaunchArgument('enable_operation_monitor', default_value='true', description='Launch operation monitor'),
        DeclareLaunchArgument('operations_input_topic', default_value='/operations_master/input',
                              description='Operations-master input topic for detector/custom errors'),
        DeclareLaunchArgument('collision_event_topic', default_value='/operations_master/detectors/collision',
                              description='Collision detector topic with joint-level collision context'),
        DeclareLaunchArgument('collision_coll_id_topic', default_value='/franka_collision_svd/coll_id',
                              description='Collision detector Float64MultiArray topic (existing SVD detector output)'),
        DeclareLaunchArgument('operations_status_topic', default_value='/operations_master/status',
                              description='Consolidated operations-master status topic'),
        DeclareLaunchArgument('handover_state_topic', default_value='/handover_state',
                              description='Latched handover state topic'),
        DeclareLaunchArgument('mode_topic', default_value='/task_state/mode',
                              description='FSM mode topic for Servo stop'),
        DeclareLaunchArgument('motion_goal_topic', default_value='/task_state/motion_goal',
                              description='Combined phase+target topic for motion execution'),
        DeclareLaunchArgument('start_servo_service', default_value='/servo_node/start_servo',
                              description='Servo start service'),
        DeclareLaunchArgument('latch_manual', default_value='true', description='Latch manual mode after collision'),
        DeclareLaunchArgument('collision_coll_id_activation_threshold', default_value='0.1',
                              description='Activation threshold for coll_id score payloads'),
        DeclareLaunchArgument('cooldown_sec', default_value='0.0',
                              description='Minimum time between manual triggers from monitor'),
        DeclareLaunchArgument('servo_trajectory_topic', default_value='/command_estimator/trajectory',
                              description='Trajectory topic for command_estimator'),
        DeclareLaunchArgument('servo_play_topic', default_value='/command_estimator/play',
                              description='Play/pause topic for command_estimator'),
        DeclareLaunchArgument('servo_ready_topic', default_value='/command_estimator/ready',
                              description='Ready topic for command_estimator'),
        DeclareLaunchArgument('servo_done_topic', default_value='/command_estimator/done',
                              description='Done topic for command_estimator'),
        DeclareLaunchArgument('servo_ready_timeout', default_value='2.0',
                              description='Wait time for command_estimator ready (s)'),
        DeclareLaunchArgument('servo_execute_timeout', default_value='15.0',
                              description='Wait time for command_estimator done (s)'),
        DeclareLaunchArgument('playback_mode', default_value='action',
                              description='Trajectory playback backend: action or legacy'),
        DeclareLaunchArgument('playback_action_name', default_value='/trajectory_playback/execute',
                              description='Action name for trajectory playback controller'),
        DeclareLaunchArgument('fsm_params_file',
                              default_value=PathJoinSubstitution([
                                  FindPackageShare('taskmaster'),
                                  'config',
                                  'task_state_machine_default.yaml',
                              ]),
                              description='Task state machine params YAML'),
        DeclareLaunchArgument('motion_executor_params_file',
                              default_value=PathJoinSubstitution([
                                  FindPackageShare('lxv_bringup'),
                                  'config',
                                  'motion_executor_constraints.yaml',
                              ]),
                              description='Motion executor planning constraints YAML'),
    ]

    arm_id = LaunchConfiguration('arm_id')
    load_gripper = LaunchConfiguration('load_gripper')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    servo_config = LaunchConfiguration('servo_config')
    enable_servo = LaunchConfiguration('enable_servo')
    arm_group = LaunchConfiguration('arm_group')
    eef_link = LaunchConfiguration('eef_link')
    world_frame = LaunchConfiguration('world_frame')
    reference_frame = LaunchConfiguration('reference_frame')

    velocity_scaling = LaunchConfiguration('velocity_scaling')
    acceleration_scaling = LaunchConfiguration('acceleration_scaling')
    planning_time = LaunchConfiguration('planning_time')
    num_planning_attempts = LaunchConfiguration('num_planning_attempts')
    allow_replanning = LaunchConfiguration('allow_replanning')
    failure_to_manual = LaunchConfiguration('failure_to_manual')
    enable_robot_command = LaunchConfiguration('enable_robot_command')
    command_topic = LaunchConfiguration('command_topic')
    twist_topic = LaunchConfiguration('twist_topic')
    command_frame = LaunchConfiguration('command_frame')
    command_publish_rate = LaunchConfiguration('command_publish_rate')
    command_linear_speed = LaunchConfiguration('command_linear_speed')
    command_vertical_speed = LaunchConfiguration('command_vertical_speed')
    command_angular_speed = LaunchConfiguration('command_angular_speed')
    command_timeout = LaunchConfiguration('command_timeout')
    command_set_servo_command_type = LaunchConfiguration('command_set_servo_command_type')
    command_auto_start_servo = LaunchConfiguration('command_auto_start_servo')
    command_require_start_servo = LaunchConfiguration('command_require_start_servo')
    command_require_manual_mode = LaunchConfiguration('command_require_manual_mode')
    launch_command_ui = LaunchConfiguration('launch_command_ui')
    command_ui_repeat_rate = LaunchConfiguration('command_ui_repeat_rate')
    servo_command_service = LaunchConfiguration('servo_command_service')
    gripper_home_on_start = LaunchConfiguration('gripper_home_on_start')
    enable_operation_monitor = LaunchConfiguration('enable_operation_monitor')
    operations_input_topic = LaunchConfiguration('operations_input_topic')
    collision_event_topic = LaunchConfiguration('collision_event_topic')
    collision_coll_id_topic = LaunchConfiguration('collision_coll_id_topic')
    operations_status_topic = LaunchConfiguration('operations_status_topic')
    handover_state_topic = LaunchConfiguration('handover_state_topic')
    mode_topic = LaunchConfiguration('mode_topic')
    motion_goal_topic = LaunchConfiguration('motion_goal_topic')
    start_servo_service = LaunchConfiguration('start_servo_service')
    latch_manual = LaunchConfiguration('latch_manual')
    collision_coll_id_activation_threshold = LaunchConfiguration('collision_coll_id_activation_threshold')
    cooldown_sec = LaunchConfiguration('cooldown_sec')
    servo_trajectory_topic = LaunchConfiguration('servo_trajectory_topic')
    servo_play_topic = LaunchConfiguration('servo_play_topic')
    servo_ready_topic = LaunchConfiguration('servo_ready_topic')
    servo_done_topic = LaunchConfiguration('servo_done_topic')
    servo_ready_timeout = LaunchConfiguration('servo_ready_timeout')
    servo_execute_timeout = LaunchConfiguration('servo_execute_timeout')
    playback_mode = LaunchConfiguration('playback_mode')
    playback_action_name = LaunchConfiguration('playback_action_name')

    fsm_params_file = LaunchConfiguration('fsm_params_file')
    motion_executor_params_file = LaunchConfiguration('motion_executor_params_file')

    effective_command_frame = PythonExpression([
        "'", command_frame, "' if '", command_frame, "' not in ('', 'auto') else ('fr3_hand' if '",
        load_gripper, "' == 'true' else 'fr3_link8')"
    ])

    legacy_playback_condition = IfCondition(PythonExpression(["'", playback_mode, "' == 'legacy'"]))
    action_playback_condition = IfCondition(PythonExpression(["'", playback_mode, "' != 'legacy'"]))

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
        condition=IfCondition(enable_servo),
    )

    command_estimator = Node(
        package='lxv_bringup',
        executable='command_estimator_node',
        name='command_estimator',
        output='screen',
        parameters=[
            {'arm_id': arm_id},
            {'world_frame': world_frame},
            {'use_sim_time': True},
            {'joint_state_topic': '/joint_states'},
            {'trajectory_topic': servo_trajectory_topic},
        ],
        condition=legacy_playback_condition,
    )

    trajectory_playback_controller = Node(
        package='lxv_bringup',
        executable='trajectory_playback_controller_node',
        name='trajectory_playback_controller',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'world_frame': world_frame},
            {'joint_state_topic': '/joint_states'},
            {'joint_jog_topic': '/servo_node/delta_joint_cmds'},
            {'action_name': playback_action_name},
        ],
        condition=action_playback_condition,
    )

    motion_executor = Node(
        package='lxv_bringup',
        executable='motion_executor_node',
        name='motion_executor',
        output='screen',
        parameters=[
            motion_executor_params_file,
            {'use_sim_time': True},
            {'arm_id': arm_id},
            {'arm_group': arm_group},
            {'eef_link': eef_link},
            {'reference_frame': reference_frame},
            {'planning_time': ParameterValue(planning_time, value_type=float)},
            {'num_planning_attempts': ParameterValue(num_planning_attempts, value_type=int)},
            {'velocity_scaling': ParameterValue(velocity_scaling, value_type=float)},
            {'acceleration_scaling': ParameterValue(acceleration_scaling, value_type=float)},
            {'allow_replanning': ParameterValue(allow_replanning, value_type=bool)},
            {'robot_description': ParameterValue(robot_description_content, value_type=str)},
            {'robot_description_semantic': ParameterValue(robot_description_semantic_content, value_type=str)},
            {'load_gripper': load_gripper},
            {'use_action_gripper': True},
            {'use_fake_hardware': False},
            {'servo_trajectory_topic': servo_trajectory_topic},
            {'servo_play_topic': servo_play_topic},
            {'servo_ready_topic': servo_ready_topic},
            {'servo_done_topic': servo_done_topic},
            {'motion_goal_topic': motion_goal_topic},
            {'mode_topic': mode_topic},
            {'operations_status_topic': operations_status_topic},
            {'servo_ready_timeout': ParameterValue(servo_ready_timeout, value_type=float)},
            {'servo_execute_timeout': ParameterValue(servo_execute_timeout, value_type=float)},
            {'playback_mode': playback_mode},
            {'playback_action_name': playback_action_name},
            {'gripper_home_on_start': ParameterValue(gripper_home_on_start, value_type=bool)},
        ],
    )

    task_state_machine = Node(
        package='taskmaster',
        executable='task_state_machine_smacc2_node',
        name='task_state_machine',
        output='screen',
        parameters=[
            fsm_params_file,
            {'use_sim_time': True},
            {'frame_id': world_frame},
            {'failure_to_manual': ParameterValue(failure_to_manual, value_type=bool)},
            {'motion_goal_topic': motion_goal_topic},
            {'operations_status_topic': operations_status_topic},
        ],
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
            {'publish_rate': ParameterValue(command_publish_rate, value_type=float)},
            {'linear_speed': ParameterValue(command_linear_speed, value_type=float)},
            {'vertical_speed': ParameterValue(command_vertical_speed, value_type=float)},
            {'angular_speed': ParameterValue(command_angular_speed, value_type=float)},
            {'command_timeout': ParameterValue(command_timeout, value_type=float)},
            {'set_servo_command_type': ParameterValue(command_set_servo_command_type, value_type=bool)},
            {'auto_start_servo': ParameterValue(command_auto_start_servo, value_type=bool)},
            {'require_start_servo': ParameterValue(command_require_start_servo, value_type=bool)},
            {'servo_command_service': servo_command_service},
            {'start_servo_service': start_servo_service},
            {'require_manual_mode': ParameterValue(command_require_manual_mode, value_type=bool)},
            {'mode_topic': mode_topic},
        ],
        condition=IfCondition(enable_robot_command),
    )

    command_ui = Node(
        package='lxv_bringup',
        executable='robot_command_ui.py',
        name='robot_command_ui',
        output='screen',
        parameters=[
            {'command_topic': command_topic},
            {'repeat_rate': ParameterValue(command_ui_repeat_rate, value_type=float)},
            {'collision_coll_id_topic': collision_coll_id_topic},
        ],
        condition=IfCondition(launch_command_ui),
    )

    operation_monitor = Node(
        package='lxv_bringup',
        executable='operation_monitor_node',
        name='operation_monitor',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'collision_coll_id_topic': collision_coll_id_topic},
            {'operations_status_topic': operations_status_topic},
            {'handover_state_topic': handover_state_topic},
            {'latch_manual': ParameterValue(latch_manual, value_type=bool)},
            {'collision_coll_id_activation_threshold': ParameterValue(
                collision_coll_id_activation_threshold, value_type=float)},
            {'cooldown_sec': ParameterValue(cooldown_sec, value_type=float)},
        ],
        condition=IfCondition(enable_operation_monitor),
    )

    servo_delayed = TimerAction(period=16.0, actions=[servo_node])
    monitor_delayed = TimerAction(period=17.0, actions=[operation_monitor])
    estimator_delayed = TimerAction(period=18.0, actions=[command_estimator])
    playback_delayed = TimerAction(period=18.0, actions=[trajectory_playback_controller])
    command_delayed = TimerAction(period=18.0, actions=[robot_command_node])
    executor_delayed = TimerAction(period=19.0, actions=[motion_executor])
    fsm_delayed = TimerAction(period=20.0, actions=[task_state_machine])
    ui_delayed = TimerAction(period=21.0, actions=[command_ui])

    return LaunchDescription([
        *declared_arguments,
        moveit_gazebo,
        servo_delayed,
        monitor_delayed,
        estimator_delayed,
        playback_delayed,
        command_delayed,
        executor_delayed,
        fsm_delayed,
        ui_delayed,
    ])
