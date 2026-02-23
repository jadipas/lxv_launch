"""
Rosbag Recording Component Launch File

Launches rosbag2 recording with session metadata management.

MODULARITY NOTES:
    - This component handles FR3-specific defaults but can be extended
    - For truly generic rosbag recording, pass all topics via 'topics' argument
    - Default robot topics are added automatically based on arm_id/load_gripper
    
USAGE:
    Basic FR3 recording:
        ros2 launch lxv_bringup rosbag.launch.py
    
    Add camera topics:
        ros2 launch lxv_bringup rosbag.launch.py \
            additional_topics:="/camera/color/image_raw,/camera/depth/image_rect_raw"
    
    Or use perception flag:
        ros2 launch lxv_bringup rosbag.launch.py record_perception:=true
    
    Pure topic list (override defaults):
        ros2 launch lxv_bringup rosbag.launch.py \
            topics:="/my_topic1,/my_topic2" use_default_topics:=false
    
MULTI-MACHINE RECORDING:
    - Rosbag can run on any machine that can discover the topics
    - Ensure ROS_DOMAIN_ID matches across machines
    - Set ROS_LOCALHOST_ONLY=0 on all machines
    - Network must allow DDS multicast/unicast
    - Use LXV_BRINGUP_BAG_DIR env var to control output location per machine
    
SYNCHRONIZATION:
    - All topics are recorded with timestamps
    - Use message_filters or approximate time sync when playing back
    - No special recording-time synchronization needed

KNOWN LIMITATIONS:
    - Stopping based on node exit works only for nodes in same launch context
    - For cross-machine coordination, use manual stop (Ctrl-C) or time-based duration
"""

import os
import datetime
import json
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch.events import ExecutionComplete
from launch_ros.actions import Node
import yaml


def write_session_metadata(context, *args, **kwargs):
    """Write session metadata file after recording completes."""
    # Get the bag path and topics from context
    bag_output_path = context.launch_configurations.get('_rosbag_output_path', '')
    bag_topics_str = context.launch_configurations.get('_rosbag_topics', '')
    
    if not bag_output_path:
        return
    
    os.makedirs(bag_output_path, exist_ok=True)
    
    # Parse topics back from string
    bag_topics = bag_topics_str.split('|||') if bag_topics_str else []
    
    metadata = {
        'bag_path': bag_output_path,
        'recorded_topics': bag_topics,
        'launch_arguments': {},
        'timestamp': datetime.datetime.now().isoformat(),
    }
    
    for key, value in context.launch_configurations.items():
        if not key.startswith('_rosbag_'):  # Skip internal temp vars
            metadata['launch_arguments'][key] = value
    
    metadata_path = os.path.join(bag_output_path, 'session_metadata.yaml')
    with open(metadata_path, 'w', encoding='utf-8') as metadata_file:
        yaml.safe_dump(metadata, metadata_file, sort_keys=True)


def generate_rosbag_recording(context, *args, **kwargs):
    """Generate rosbag recording process and handlers."""
    arm_id = LaunchConfiguration('arm_id')
    load_gripper = LaunchConfiguration('load_gripper')
    bag_output_path_arg = LaunchConfiguration('bag_output_path')
    additional_topics = LaunchConfiguration('additional_topics')
    topics = LaunchConfiguration('topics')
    use_default_topics = LaunchConfiguration('use_default_topics')
    record_perception = LaunchConfiguration('record_perception')
    perception_topics = LaunchConfiguration('perception_topics')
    use_control = LaunchConfiguration('use_control')
    control_topic = LaunchConfiguration('control_topic')
    auto_start = LaunchConfiguration('auto_start')
    
    arm_id_str = context.perform_substitution(arm_id)
    load_gripper_str = context.perform_substitution(load_gripper)
    bag_output_path_str = context.perform_substitution(bag_output_path_arg)
    additional_topics_str = context.perform_substitution(additional_topics)
    topics_str = context.perform_substitution(topics)
    use_default_topics_str = context.perform_substitution(use_default_topics)
    record_perception_str = context.perform_substitution(record_perception)
    perception_topics_str = context.perform_substitution(perception_topics)
    use_control_str = context.perform_substitution(use_control)
    control_topic_str = context.perform_substitution(control_topic)
    auto_start_str = context.perform_substitution(auto_start)
    
    # Determine bag output path
    if not bag_output_path_str or bag_output_path_str == '':
        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        bag_base_dir = os.environ.get('LXV_BRINGUP_BAG_DIR')

        os.makedirs(bag_base_dir, exist_ok=True)
        bag_output_path_str = os.path.join(
            bag_base_dir,
            f'{arm_id_str}_{timestamp}',
        )
    
    # Determine topics to record
    bag_topics = []
    
    # Option 1: Pure topic list (override mode)
    if topics_str:
        bag_topics = [t.strip() for t in topics_str.split(',') if t.strip()]
    
    # Option 2: Use default FR3 robot topics
    if use_default_topics_str.lower() in ('true', '1', 'yes', 'on'):
        default_topics = [
            '/joint_states',
            f'/{arm_id_str}_arm_controller/state',
        ]
        
        if load_gripper_str.lower() in ('true', '1', 'yes', 'on'):
            default_topics.append(f'/{arm_id_str}_gripper_controller/state')
        
        bag_topics.extend(default_topics)
    
    # Add perception topics if requested
    if record_perception_str.lower() in ('true', '1', 'yes', 'on'):
        if perception_topics_str:
            # Custom perception topics provided
            perception_list = [t.strip() for t in perception_topics_str.split(',') if t.strip()]
            bag_topics.extend(perception_list)
        else:
            # Default RealSense D435i topics
            default_perception = [
                '/camera/color/image_raw',
                '/camera/depth/image_rect_raw',
                '/camera/color/camera_info',
                '/camera/depth/camera_info',
            ]
            bag_topics.extend(default_perception)
    
    # Add any additional topics
    if additional_topics_str:
        extra_topics = [t.strip() for t in additional_topics_str.split(',') if t.strip()]
        bag_topics.extend(extra_topics)
    
    # Remove duplicates while preserving order
    seen = set()
    bag_topics = [t for t in bag_topics if not (t in seen or seen.add(t))]
    
    # Store in context for metadata handler
    context.launch_configurations['_rosbag_output_path'] = bag_output_path_str
    context.launch_configurations['_rosbag_topics'] = '|||'.join(bag_topics)

    launch_arguments = {}
    for key, value in context.launch_configurations.items():
        if not key.startswith('_rosbag_'):
            launch_arguments[key] = value
    launch_arguments_json = json.dumps(launch_arguments, sort_keys=True)

    use_control_enabled = use_control_str.lower() in ('true', '1', 'yes', 'on')
    auto_start_enabled = auto_start_str.lower() in ('true', '1', 'yes', 'on')

    if use_control_enabled:
        rosbag_control_node = Node(
            package='lxv_bringup',
            executable='rosbag_control_node.py',
            name='rosbag_control',
            output='screen',
            parameters=[
                {'bag_output_path': bag_output_path_str},
                {'bag_topics': bag_topics},
                {'control_topic': control_topic_str},
                {'auto_start': auto_start_enabled},
                {'launch_arguments_json': launch_arguments_json},
            ],
        )
        return [rosbag_control_node]
    
    # Rosbag record process
    rosbag_record_process = ExecuteProcess(
        name='rosbag_recorder',
        cmd=[
            'ros2', 'bag', 'record',
            '-o', bag_output_path_str,
            *bag_topics,
        ],
        output='screen',
        shell=False,
    )
    
    # Handler to write metadata after recording finishes
    # This fires when rosbag is stopped (Ctrl-C or process exit)
    rosbag_finalize_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=rosbag_record_process,
            on_exit=[OpaqueFunction(function=write_session_metadata)],
        )
    )
    
    return [rosbag_record_process, rosbag_finalize_handler]


def generate_launch_description():
    # Declare arguments
    declared_arguments = [
        DeclareLaunchArgument(
            'arm_id',
            default_value='fr3',
            description='Robot arm ID (fer or fr3) - used for default topic names'
        ),
        DeclareLaunchArgument(
            'load_gripper',
            default_value='true',
            description='Whether gripper is loaded (affects default recorded topics)'
        ),
        DeclareLaunchArgument(
            'bag_output_path',
            default_value='',
            description='Output path for bag file (empty = auto-generate with timestamp in $LXV_BRINGUP_BAG_DIR)'
        ),
        DeclareLaunchArgument(
            'topics',
            default_value='',
            description='Comma-separated list of topics to record (overrides defaults if use_default_topics:=false)'
        ),
        DeclareLaunchArgument(
            'use_default_topics',
            default_value='true',
            description='Whether to include default FR3 robot topics (/joint_states, controller states)'
        ),
        DeclareLaunchArgument(
            'additional_topics',
            default_value='',
            description='Comma-separated list of additional topics to record (added to defaults)'
        ),
        DeclareLaunchArgument(
            'record_perception',
            default_value='false',
            description='Whether to record default perception topics (camera, etc.)'
        ),
        DeclareLaunchArgument(
            'perception_topics',
            default_value='',
            description='Comma-separated perception topics to record (if record_perception:=true, empty=use RealSense defaults)'
        ),
        DeclareLaunchArgument(
            'use_control',
            default_value='false',
            description='Use rosbag control node that starts/stops recording via control_topic'
        ),
        DeclareLaunchArgument(
            'control_topic',
            default_value='/task_state/rosbag_control',
            description='Control topic for rosbag start/stop commands (std_msgs/String)'
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='true',
            description='Auto-start recording when using control mode'
        ),
    ]
    
    # Generate rosbag recording
    rosbag_launcher = OpaqueFunction(function=generate_rosbag_recording)
    
    return LaunchDescription(declared_arguments + [rosbag_launcher])
