"""
PC B FSM + Motion Executor + Playback Controller + Rosbag Launch File

Runs task_state_machine_node, motion_executor_node, trajectory_playback_controller_node
(or legacy command_estimator_node), and rosbag recording.
Designed to connect to PC A over the ROS 2 network (real robot setup).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

import os
import yaml


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('arm_id', default_value='fr3', description='Robot arm ID'),
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.123', description='Robot IP (for URDF xacro)'),
        DeclareLaunchArgument('load_gripper', default_value='true', description='Include gripper'),
        DeclareLaunchArgument('arm_group', default_value='fr3_arm', description='MoveIt arm group'),
        DeclareLaunchArgument('eef_link', default_value='fr3_hand', description='End-effector link'),
        DeclareLaunchArgument('world_frame', default_value='world', description='World frame for targets'),
        DeclareLaunchArgument('reference_frame', default_value='world', description='MoveIt reference frame'),
        DeclareLaunchArgument('velocity_scaling', default_value='0.5', description='MoveIt velocity scaling'),
        DeclareLaunchArgument('acceleration_scaling', default_value='0.5', description='MoveIt acceleration scaling'),
        DeclareLaunchArgument('planning_time', default_value='5.0', description='MoveIt planning time'),
        DeclareLaunchArgument('num_planning_attempts', default_value='2', description='Planning attempts'),
        DeclareLaunchArgument('allow_replanning', default_value='true', description='Allow replanning'),
        DeclareLaunchArgument('planning_pipeline_id', default_value='ompl',
                              description='MoveIt planning pipeline ID'),
        DeclareLaunchArgument('planner_id', default_value='RRTConnectkConfigDefault',
                              description='MoveIt planner ID'),
        DeclareLaunchArgument('use_approximate_joint_target', default_value='true',
                              description='Use MoveIt approximate IK joint target for phase goals'),
        DeclareLaunchArgument('use_named_target_for_homing', default_value='true',
                              description='Use MoveIt named target for homing phase'),
        DeclareLaunchArgument('homing_phase_name', default_value='HOMING',
                              description='Phase name that should use named homing target'),
        DeclareLaunchArgument('homing_named_target', default_value='ready',
                              description='MoveIt named target used for homing phase'),
        DeclareLaunchArgument('goal_joint_tolerance', default_value='0.01',
                              description='Joint-space goal tolerance for phase planning'),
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
        DeclareLaunchArgument('command_auto_start_servo', default_value='true',
                              description='Start/unpause Servo at command node startup'),
        DeclareLaunchArgument('command_require_start_servo', default_value='false',
                              description='Abort if Servo start service is unavailable'),
        DeclareLaunchArgument('command_require_manual_mode', default_value='true',
                              description='Accept commands only in manual mode'),
        DeclareLaunchArgument('launch_command_ui', default_value='false', description='Launch robot command UI'),
        DeclareLaunchArgument('command_ui_repeat_rate', default_value='10.0',
                              description='Robot command UI publish rate (Hz)'),
        DeclareLaunchArgument('enable_operation_monitor', default_value='true',
                              description='Launch operation monitor'),
        DeclareLaunchArgument('handover_state_topic', default_value='/handover_state',
                              description='Latched handover state topic'),
        DeclareLaunchArgument('mode_topic', default_value='/task_state/mode',
                              description='FSM mode topic for manual gating'),
        DeclareLaunchArgument('motion_goal_topic', default_value='/task_state/motion_goal',
                              description='Combined phase+target topic for motion execution'),
        DeclareLaunchArgument('operations_input_topic', default_value='/operations_master/input',
                              description='Operations-master input topic for detector/custom errors'),
        DeclareLaunchArgument('collision_event_topic', default_value='/operations_master/detectors/collision',
                              description='Collision detector topic with joint-level collision context'),
        DeclareLaunchArgument('collision_coll_id_topic', default_value='/franka_collision_svd/coll_id',
                              description='Collision detector Float64MultiArray topic (existing SVD detector output)'),
        DeclareLaunchArgument('operations_status_topic', default_value='/operations_master/status',
                              description='Consolidated operations-master status topic'),
        DeclareLaunchArgument('start_servo_service', default_value='/servo_node/start_servo',
                              description='Servo start service'),
        DeclareLaunchArgument('pause_servo_service', default_value='/servo_node/pause_servo',
                              description='Servo pause service (SetBool; false=start, true=stop)'),
        DeclareLaunchArgument('latch_manual', default_value='true',
                              description='Latch manual mode after collision'),
        DeclareLaunchArgument('collision_coll_id_activation_threshold', default_value='0.1',
                              description='Activation threshold for coll_id score payloads'),
        DeclareLaunchArgument('cooldown_sec', default_value='0.0',
                              description='Minimum time between manual triggers from monitor'),
        DeclareLaunchArgument('joint_topic', default_value='/joint_states',
                              description='Joint states topic for Servo/estimator'),
        DeclareLaunchArgument('estimator_use_joint_state_header_stamp', default_value='false',
                              description='Use incoming joint_states header stamp for stale checks'),
        DeclareLaunchArgument('estimator_state_timeout', default_value='0.5',
                              description='Estimator stale joint-state timeout (s)'),
        DeclareLaunchArgument('estimator_k_track', default_value='0.4',
                              description='Estimator tracking gain'),
        DeclareLaunchArgument('estimator_max_track', default_value='0.07',
                              description='Estimator per-joint tracking clamp (rad/s)'),
        DeclareLaunchArgument('estimator_filter_alpha', default_value='0.92',
                              description='Estimator along-path LPF alpha (0..1)'),
        DeclareLaunchArgument('estimator_track_filter_alpha', default_value='0.96',
                              description='Estimator tracking-term LPF alpha (0..1)'),
        DeclareLaunchArgument('estimator_max_track_norm_ratio', default_value='0.4',
                              description='Cap ||track|| relative to ||along||'),
        DeclareLaunchArgument('estimator_tangent_lookahead', default_value='5',
                              description='Estimator tangent lookahead samples'),
        DeclareLaunchArgument('estimator_state_filter_alpha', default_value='0.85',
                              description='Joint-state LPF alpha inside command_estimator (0..1)'),
        DeclareLaunchArgument('estimator_joint_state_qos_depth', default_value='10',
                              description='Reliable joint_state subscription queue depth'),
        DeclareLaunchArgument('estimator_joint_state_qos_reliable', default_value='true',
                              description='Use reliable QoS for estimator joint_state subscription'),
        DeclareLaunchArgument('estimator_v_max', default_value='0.3',
                              description='Estimator hard joint speed clamp (rad/s)'),
        DeclareLaunchArgument('estimator_done_error_tolerance', default_value='0.08',
                              description='Terminal joint error norm threshold for DONE (rad)'),
        DeclareLaunchArgument('estimator_done_velocity_tolerance', default_value='0.05',
                              description='Terminal command velocity norm threshold for DONE (rad/s)'),
        DeclareLaunchArgument('estimator_done_settle_cycles', default_value='5',
                              description='Consecutive settled estimator cycles before DONE'),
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
        DeclareLaunchArgument('playback_server_timeout', default_value='2.0',
                              description='Wait timeout for playback action server (s)'),
        DeclareLaunchArgument('servo_command_service', default_value='/servo_node/switch_command_type',
                              description='Servo command type service'),
        DeclareLaunchArgument('estimator_initial_speed_scale', default_value='0.5',
                              description='Initial command_estimator speed scale (0..speed_scale_max)'),
        DeclareLaunchArgument('gripper_home_on_start', default_value='false',
                              description='Home gripper when motion_executor starts'),
        DeclareLaunchArgument('gripper_close_width', default_value='0.04',
                              description='Gripper close width (meters) for GRASP'),
        DeclareLaunchArgument('gripper_force', default_value='10.0',
                              description='Gripper close force (N) for GRASP'),
        DeclareLaunchArgument('gripper_eps_inner', default_value='0.02',
                              description='Gripper epsilon inner (meters) for GRASP'),
        DeclareLaunchArgument('gripper_eps_outer', default_value='0.02',
                              description='Gripper epsilon outer (meters) for GRASP'),
        DeclareLaunchArgument('startup_delay', default_value='2.0', description='Delay before starting nodes (sec)'),
        DeclareLaunchArgument('fsm_params_file',
                              default_value=PathJoinSubstitution([
                                  FindPackageShare('taskmaster'),
                                  'config',
                                  'task_state_machine_pour.yaml',
                              ]),
                              description='Task state machine params YAML'),
        DeclareLaunchArgument('motion_executor_params_file',
                              default_value=PathJoinSubstitution([
                                  FindPackageShare('lxv_bringup'),
                                  'config',
                                  'motion_executor_constraints.yaml',
                              ]),
                              description='Motion executor planning constraints YAML'),
        DeclareLaunchArgument('enable_rosbag', default_value='false', description='Enable rosbag recording'),
        DeclareLaunchArgument('bag_output_path', default_value='',
                              description='Output path for bag file (empty=auto)'),
        DeclareLaunchArgument('rosbag_use_control', default_value='true',
                              description='Use rosbag control topic to start/stop recording'),
        DeclareLaunchArgument('rosbag_control_topic', default_value='/task_state/rosbag_control',
                              description='Control topic for rosbag start/stop commands'),
        DeclareLaunchArgument('rosbag_auto_start', default_value='false',
                              description='Auto-start rosbag when using control mode'),
        DeclareLaunchArgument('use_default_topics', default_value='true',
                              description='Record default robot topics'),
        DeclareLaunchArgument(
            'additional_topics',
            default_value=(
                '/tf,/tf_static,'
                '/task_state/phase,/task_state/mode,/task_state/event,'
                '/task_state/active_target,/task_state/motion_request,'
                '/task_state/motion_goal,/task_state/motion_result,'
                '/operations_master/status'
                '/franka_robot_state_broadcaster/external_joint_torques,'
                '/franka_robot_state_broadcaster/measured_joint_states,'
                '/franka_robot_state_broadcaster/current_pose,'
                '/franka_robot_state_broadcaster/external_wrench_in_base_frame'
            ),
            description='Additional topics to record (comma-separated)'
        ),
        DeclareLaunchArgument('record_perception', default_value='true',
                              description='Record perception topics'),
        DeclareLaunchArgument(
            'perception_topics',
            default_value=(
                '/camera/camera/color/image_raw/compressed,'
                '/camera/camera/depth/image_rect_raw/compressedDepth,'
                '/camera/camera/color/camera_info,'
                '/camera/camera/depth/camera_info,'
                '/camera/camera/extrinsics/depth_to_color,'
                '/kinect2/hd/image_color_rect/compressed,'
                '/kinect2/hd/image_depth_rect/compressedDepth,'
                '/kinect2/hd/camera_info,'
                
            ),
            description='Custom perception topics if recording',
        ),
    ]

    arm_id = LaunchConfiguration('arm_id')
    robot_ip = LaunchConfiguration('robot_ip')
    load_gripper = LaunchConfiguration('load_gripper')
    arm_group = LaunchConfiguration('arm_group')
    eef_link = LaunchConfiguration('eef_link')
    world_frame = LaunchConfiguration('world_frame')
    reference_frame = LaunchConfiguration('reference_frame')
    velocity_scaling = LaunchConfiguration('velocity_scaling')
    acceleration_scaling = LaunchConfiguration('acceleration_scaling')
    planning_time = LaunchConfiguration('planning_time')
    num_planning_attempts = LaunchConfiguration('num_planning_attempts')
    allow_replanning = LaunchConfiguration('allow_replanning')
    planning_pipeline_id = LaunchConfiguration('planning_pipeline_id')
    planner_id = LaunchConfiguration('planner_id')
    use_approximate_joint_target = LaunchConfiguration('use_approximate_joint_target')
    use_named_target_for_homing = LaunchConfiguration('use_named_target_for_homing')
    homing_phase_name = LaunchConfiguration('homing_phase_name')
    homing_named_target = LaunchConfiguration('homing_named_target')
    goal_joint_tolerance = LaunchConfiguration('goal_joint_tolerance')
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
    enable_operation_monitor = LaunchConfiguration('enable_operation_monitor')
    handover_state_topic = LaunchConfiguration('handover_state_topic')
    mode_topic = LaunchConfiguration('mode_topic')
    motion_goal_topic = LaunchConfiguration('motion_goal_topic')
    operations_input_topic = LaunchConfiguration('operations_input_topic')
    collision_event_topic = LaunchConfiguration('collision_event_topic')
    collision_coll_id_topic = LaunchConfiguration('collision_coll_id_topic')
    operations_status_topic = LaunchConfiguration('operations_status_topic')
    start_servo_service = LaunchConfiguration('start_servo_service')
    pause_servo_service = LaunchConfiguration('pause_servo_service')
    latch_manual = LaunchConfiguration('latch_manual')
    collision_coll_id_activation_threshold = LaunchConfiguration('collision_coll_id_activation_threshold')
    cooldown_sec = LaunchConfiguration('cooldown_sec')
    joint_topic = LaunchConfiguration('joint_topic')
    estimator_use_joint_state_header_stamp = LaunchConfiguration('estimator_use_joint_state_header_stamp')
    estimator_state_timeout = LaunchConfiguration('estimator_state_timeout')
    estimator_k_track = LaunchConfiguration('estimator_k_track')
    estimator_max_track = LaunchConfiguration('estimator_max_track')
    estimator_filter_alpha = LaunchConfiguration('estimator_filter_alpha')
    estimator_track_filter_alpha = LaunchConfiguration('estimator_track_filter_alpha')
    estimator_max_track_norm_ratio = LaunchConfiguration('estimator_max_track_norm_ratio')
    estimator_tangent_lookahead = LaunchConfiguration('estimator_tangent_lookahead')
    estimator_state_filter_alpha = LaunchConfiguration('estimator_state_filter_alpha')
    estimator_joint_state_qos_depth = LaunchConfiguration('estimator_joint_state_qos_depth')
    estimator_joint_state_qos_reliable = LaunchConfiguration('estimator_joint_state_qos_reliable')
    estimator_v_max = LaunchConfiguration('estimator_v_max')
    estimator_done_error_tolerance = LaunchConfiguration('estimator_done_error_tolerance')
    estimator_done_velocity_tolerance = LaunchConfiguration('estimator_done_velocity_tolerance')
    estimator_done_settle_cycles = LaunchConfiguration('estimator_done_settle_cycles')
    servo_trajectory_topic = LaunchConfiguration('servo_trajectory_topic')
    servo_play_topic = LaunchConfiguration('servo_play_topic')
    servo_ready_topic = LaunchConfiguration('servo_ready_topic')
    servo_done_topic = LaunchConfiguration('servo_done_topic')
    servo_ready_timeout = LaunchConfiguration('servo_ready_timeout')
    servo_execute_timeout = LaunchConfiguration('servo_execute_timeout')
    playback_mode = LaunchConfiguration('playback_mode')
    playback_action_name = LaunchConfiguration('playback_action_name')
    playback_server_timeout = LaunchConfiguration('playback_server_timeout')
    servo_command_service = LaunchConfiguration('servo_command_service')
    estimator_initial_speed_scale = LaunchConfiguration('estimator_initial_speed_scale')
    gripper_home_on_start = LaunchConfiguration('gripper_home_on_start')
    gripper_close_width = LaunchConfiguration('gripper_close_width')
    gripper_force = LaunchConfiguration('gripper_force')
    gripper_eps_inner = LaunchConfiguration('gripper_eps_inner')
    gripper_eps_outer = LaunchConfiguration('gripper_eps_outer')
    startup_delay = LaunchConfiguration('startup_delay')

    fsm_params_file = LaunchConfiguration('fsm_params_file')
    motion_executor_params_file = LaunchConfiguration('motion_executor_params_file')

    enable_rosbag = LaunchConfiguration('enable_rosbag')
    bag_output_path = LaunchConfiguration('bag_output_path')
    rosbag_use_control = LaunchConfiguration('rosbag_use_control')
    rosbag_control_topic = LaunchConfiguration('rosbag_control_topic')
    rosbag_auto_start = LaunchConfiguration('rosbag_auto_start')
    use_default_topics = LaunchConfiguration('use_default_topics')
    additional_topics = LaunchConfiguration('additional_topics')
    record_perception = LaunchConfiguration('record_perception')
    perception_topics = LaunchConfiguration('perception_topics')

    effective_command_frame = PythonExpression([
        "'", command_frame, "' if '", command_frame, "' not in ('', 'auto') else ('fr3_hand' if '",
        load_gripper, "' == 'true' else 'fr3_link8')"
    ])
    legacy_playback_condition = IfCondition(PythonExpression(["'", playback_mode, "' == 'legacy'"]))
    action_playback_condition = IfCondition(PythonExpression(["'", playback_mode, "' != 'legacy'"]))

    # Build robot_description and semantic content locally for MoveIt client node
    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([
            FindPackageShare('franka_description'),
        'robots',
        arm_id,
        [arm_id, '.urdf.xacro']
    ]),
        ' hand:=', load_gripper,
        ' gazebo:=false',
        ' robot_ip:=', robot_ip,
        ' use_fake_hardware:=false',
        ' fake_sensor_commands:=false',
        ' ros2_control:=true',
        ' moveit_gazebo:=false'
    ])

    robot_description_semantic_content = Command([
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

    robot_description_kinematics = {}
    try:
        lxv_bringup_share = get_package_share_directory('lxv_bringup')
        kin_path = os.path.join(lxv_bringup_share, 'config', 'kinematics.yaml')
        if os.path.isfile(kin_path):
            with open(kin_path, 'r') as f:
                robot_description_kinematics = {'robot_description_kinematics': yaml.safe_load(f) or {}}
    except Exception:
        robot_description_kinematics = {}

    command_estimator = Node(
        package='lxv_bringup',
        executable='command_estimator_node',
        name='command_estimator',
        output='screen',
        parameters=[
            {'arm_id': arm_id},
            {'world_frame': world_frame},
            {'use_sim_time': False},
            {'joint_state_topic': joint_topic},
            {'trajectory_topic': servo_trajectory_topic},
            {'servo_command_service': servo_command_service},
            {'use_joint_state_header_stamp': ParameterValue(estimator_use_joint_state_header_stamp, value_type=bool)},
            {'state_timeout': ParameterValue(estimator_state_timeout, value_type=float)},
            {'k_track': ParameterValue(estimator_k_track, value_type=float)},
            {'max_track': ParameterValue(estimator_max_track, value_type=float)},
            {'filter_alpha': ParameterValue(estimator_filter_alpha, value_type=float)},
            {'track_filter_alpha': ParameterValue(estimator_track_filter_alpha, value_type=float)},
            {'max_track_norm_ratio': ParameterValue(estimator_max_track_norm_ratio, value_type=float)},
            {'tangent_lookahead': ParameterValue(estimator_tangent_lookahead, value_type=int)},
            {'state_filter_alpha': ParameterValue(estimator_state_filter_alpha, value_type=float)},
            {'joint_state_qos_depth': ParameterValue(estimator_joint_state_qos_depth, value_type=int)},
            {'joint_state_qos_reliable': ParameterValue(estimator_joint_state_qos_reliable, value_type=bool)},
            {'v_max_scalar': ParameterValue(estimator_v_max, value_type=float)},
            {'done_error_tolerance': ParameterValue(estimator_done_error_tolerance, value_type=float)},
            {'done_velocity_tolerance': ParameterValue(estimator_done_velocity_tolerance, value_type=float)},
            {'done_settle_cycles': ParameterValue(estimator_done_settle_cycles, value_type=int)},
            {'initial_speed_scale': ParameterValue(estimator_initial_speed_scale, value_type=float)},
        ],
        condition=legacy_playback_condition,
    )

    trajectory_playback_controller = Node(
        package='lxv_bringup',
        executable='trajectory_playback_controller_node',
        name='trajectory_playback_controller',
        output='screen',
        parameters=[
            {'use_sim_time': False},
            {'world_frame': world_frame},
            {'joint_state_topic': joint_topic},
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
            {'use_sim_time': False},
            {'arm_id': arm_id},
            {'arm_group': arm_group},
            {'eef_link': eef_link},
            {'reference_frame': reference_frame},
            {'planning_time': ParameterValue(planning_time, value_type=float)},
            {'num_planning_attempts': ParameterValue(num_planning_attempts, value_type=int)},
            {'velocity_scaling': ParameterValue(velocity_scaling, value_type=float)},
            {'acceleration_scaling': ParameterValue(acceleration_scaling, value_type=float)},
            {'allow_replanning': ParameterValue(allow_replanning, value_type=bool)},
            {'planning_pipeline_id': planning_pipeline_id},
            {'planner_id': planner_id},
            {'use_approximate_joint_target': ParameterValue(use_approximate_joint_target, value_type=bool)},
            {'use_named_target_for_homing': ParameterValue(use_named_target_for_homing, value_type=bool)},
            {'homing_phase_name': homing_phase_name},
            {'homing_named_target': homing_named_target},
            {'goal_joint_tolerance': ParameterValue(goal_joint_tolerance, value_type=float)},
            {'robot_description': ParameterValue(robot_description_content, value_type=str)},
            {'robot_description_semantic': ParameterValue(robot_description_semantic_content, value_type=str)},
            robot_description_kinematics,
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
            {'playback_server_timeout': ParameterValue(playback_server_timeout, value_type=float)},
            {'gripper_home_on_start': ParameterValue(gripper_home_on_start, value_type=bool)},
            {'gripper_close_width': ParameterValue(gripper_close_width, value_type=float)},
            {'gripper_force': ParameterValue(gripper_force, value_type=float)},
            {'gripper_eps_inner': ParameterValue(gripper_eps_inner, value_type=float)},
            {'gripper_eps_outer': ParameterValue(gripper_eps_outer, value_type=float)},
        ],
    )

    task_state_machine = Node(
        package='taskmaster',
        executable='task_state_machine_smacc2_node',
        name='task_state_machine',
        output='screen',
        parameters=[
            fsm_params_file,
            {'use_sim_time': False},
            {'frame_id': world_frame},
            {'failure_to_manual': ParameterValue(failure_to_manual, value_type=bool)},
            {'homing_phase_name': homing_phase_name},
            {'rosbag_control_topic': rosbag_control_topic},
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
            {'use_sim_time': False},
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
            {'pause_servo_service': pause_servo_service},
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
            {'use_sim_time': False},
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

    rosbag = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('lxv_bringup'), 'launch', 'components', 'rosbag.launch.py'])
        ]),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'bag_output_path': bag_output_path,
            'use_control': rosbag_use_control,
            'control_topic': rosbag_control_topic,
            'auto_start': rosbag_auto_start,
            'use_default_topics': use_default_topics,
            'additional_topics': additional_topics,
            'record_perception': record_perception,
            'perception_topics': perception_topics,
        }.items(),
        condition=IfCondition(enable_rosbag),
    )

    estimator_delayed = TimerAction(
        period=PythonExpression([startup_delay, ' + 1.0']),
        actions=[command_estimator]
    )
    playback_delayed = TimerAction(
        period=PythonExpression([startup_delay, ' + 1.0']),
        actions=[trajectory_playback_controller]
    )
    monitor_delayed = TimerAction(
        period=PythonExpression([startup_delay, ' + 1.0']),
        actions=[operation_monitor]
    )
    command_delayed = TimerAction(
        period=PythonExpression([startup_delay, ' + 1.0']),
        actions=[robot_command_node]
    )
    executor_delayed = TimerAction(
        period=PythonExpression([startup_delay, ' + 2.0']),
        actions=[motion_executor]
    )
    fsm_delayed = TimerAction(
        period=PythonExpression([startup_delay, ' + 3.0']),
        actions=[task_state_machine]
    )
    ui_delayed = TimerAction(
        period=PythonExpression([startup_delay, ' + 4.0']),
        actions=[command_ui]
    )

    return LaunchDescription([
        *declared_arguments,
        rosbag,
        estimator_delayed,
        playback_delayed,
        monitor_delayed,
        command_delayed,
        executor_delayed,
        fsm_delayed,
        ui_delayed,
    ])
