"""
ROS2 Controllers Component Launch File

Launches ros2_control node and spawns controllers.

Dependencies:
    - Requires robot_description to be available (from robot_description.launch.py)
    - Controller manager namespace defaults to /controller_manager

Modes:
    - Gazebo: Uses position interface, joint_state_broadcaster always spawned
    - Fake hardware: Uses position interface, joint_state_broadcaster spawned
    - Real hardware: Uses effort interface, franka_robot_state_broadcaster spawned

⚠️  CRITICAL GRIPPER BEHAVIOR:
    - Fake Hardware + load_gripper:=true → Gripper controller will FAIL
      Reason: Finger joint interfaces NOT exposed (franka_description only exposes them when gazebo:=true)
    - Gazebo + load_gripper:=true → Gripper controller works normally
    - Real Hardware → Use franka_gripper action server, NOT ros2_control gripper controller
    
    Recommendation: Set load_gripper:=false when use_fake_hardware:=true
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_controller_nodes(context, *args, **kwargs):
    """Generate controller nodes based on hardware configuration."""
    arm_id = LaunchConfiguration('arm_id')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    load_gripper = LaunchConfiguration('load_gripper')
    gazebo = LaunchConfiguration('gazebo')
    controller_manager_name = LaunchConfiguration('controller_manager_name')
    robot_description_content = LaunchConfiguration('robot_description_content')
    
    arm_id_str = context.perform_substitution(arm_id)
    use_fake_hardware_str = context.perform_substitution(use_fake_hardware)
    load_gripper_str = context.perform_substitution(load_gripper)
    gazebo_str = context.perform_substitution(gazebo)
    controller_manager_name_str = context.perform_substitution(controller_manager_name)
    nodes = []
    
    # Warning if using fake hardware with gripper enabled
    if use_fake_hardware_str == 'true' and load_gripper_str == 'true' and gazebo_str == 'false':
        print("\n" + "="*80)
        print("⚠️  WARNING: Gripper controller will FAIL with fake hardware!")
        print("="*80)
        print("Reason: Finger joint interfaces are NOT exposed in fake hardware mode.")
        print("        They are only available when gazebo:=true (see franka_arm.ros2_control.xacro)")
        print("\nSolutions:")
        print("  1. Set load_gripper:=false for fake hardware testing")
        print("  2. Use gazebo:=true if you need gripper control in simulation")
        print("  3. For real hardware, use franka_gripper action server instead")
        print("="*80 + "\n")
    # Don't force early evaluation of robot_description; let Node resolve it at launch time.
    # This avoids races where the value isn't set yet when OpaqueFunction runs.
    
    # Select appropriate controller config based on mode
    if gazebo_str == 'true':
        # Gazebo mode: uses position interface, controller_manager provided by Gazebo
        ros_controllers_path = os.path.join(
            get_package_share_directory('lxv_bringup'),
            'config',
            f'{arm_id_str}_ros_controllers_gazebo.yaml',
        )
    elif use_fake_hardware_str == 'true':
        # Fake hardware mode: uses position interface
        ros_controllers_path = os.path.join(
            get_package_share_directory('lxv_bringup'),
            'config',
            f'{arm_id_str}_ros_controllers_fake.yaml',
        )
    else:
        # Real hardware mode: prefer a local override, fall back to vendor config.
        ros_controllers_path = os.path.join(
            get_package_share_directory('lxv_bringup'),
            'config',
            f'{arm_id_str}_ros_controllers_real.yaml',
        )
        if not os.path.isfile(ros_controllers_path):
            ros_controllers_path = os.path.join(
                get_package_share_directory('franka_fr3_moveit_config'),
                'config',
                f'{arm_id_str}_ros_controllers.yaml',
            )

    nodes.append(
        LogInfo(
            msg=(
                f"[controllers.launch] Using ros2_control config: {ros_controllers_path} "
                f"(arm_id={arm_id_str}, gazebo={gazebo_str}, use_fake_hardware={use_fake_hardware_str})"
            )
        )
    )
    nodes.append(LogInfo(msg=f"[controllers.launch] ros2_control config exists={os.path.isfile(ros_controllers_path)}"))
    
    # ros2_control node (not needed for Gazebo - it has its own controller_manager)
    if gazebo_str != 'true':
        nodes.append(
            LogInfo(
                msg=(
                    "[controllers.launch] Starting controller_manager with parameters from: "
                    f"{ros_controllers_path}"
                )
            )
        )
        ros2_control_node = Node(
            package='controller_manager',
            executable='ros2_control_node',  # Portable - resolved via AMENT_PREFIX_PATH
            name='controller_manager',
            # prefix=['taskset -c 12'],
            parameters=[
                {'robot_description': ParameterValue(
                    robot_description_content,
                    value_type=str
                )},
                ros_controllers_path
            ],
            output={'stdout': 'screen', 'stderr': 'screen'},
            on_exit=Shutdown(),
            arguments=['--ros-args', '--log-level', 'controller_manager:=info'],
        )
        nodes.append(ros2_control_node)
    
    # Only pass param files to spawners when Gazebo owns controller_manager.
    # For real/fake hardware, ros2_control_node already loaded the YAML and
    # passing it again can trigger "params_file" errors in newer spawner CLI.
    spawner_param_args = []
    if gazebo_str == 'true':
        spawner_param_args = ['--param-file', ros_controllers_path]

    # Joint state broadcaster
    # - Gazebo: Always spawned (Gazebo doesn't provide franka_robot_state_broadcaster)
    # - Fake hardware: Spawned (provides joint states)
    # - Real hardware: ALSO spawned (MoveIt needs /joint_states topic)
    #   Note: franka_robot_state_broadcaster publishes to /franka/joint_states,
    #         but MoveIt expects /joint_states, so we need both broadcasters.
    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        name='spawner_joint_state_broadcaster',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', controller_manager_name_str,
            *spawner_param_args,
            '--activate',
        ],
        output='screen',
    )
    nodes.append(
        LogInfo(
            msg=(
                "[controllers.launch] Spawning controller 'joint_state_broadcaster' "
                f"(controller_manager={controller_manager_name_str}, config={ros_controllers_path})"
            )
        )
    )
    nodes.append(load_joint_state_broadcaster)
    
    # Arm controller (always spawned)
    # For real hardware, check if controller is already loaded (during restart/recovery)
    # If controller exists but isn't active, reactivate it; otherwise load fresh
    load_arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        name='spawner_arm_controller',
        arguments=[
            f'{arm_id_str}_arm_controller',
            '--controller-manager', controller_manager_name_str,
            *spawner_param_args,
            '--activate',
            '--controller-manager-timeout', '120.0',
        ],
        output='screen',
    )
    nodes.append(
        LogInfo(
            msg=(
                f"[controllers.launch] Spawning controller '{arm_id_str}_arm_controller' "
                f"(controller_manager={controller_manager_name_str}, config={ros_controllers_path})"
            )
        )
    )
    
    # Gripper controller (only for Gazebo and fake hardware, not real hardware)
    # Real hardware uses franka_gripper action server instead
    gripper_controller_condition = IfCondition(PythonExpression([
        "'", load_gripper, "' == 'true' and ('", gazebo, "' == 'true' or '", use_fake_hardware, "' == 'true')"
    ]))
    load_gripper_controller = Node(
        package='controller_manager',
        executable='spawner',
        name='spawner_gripper_controller',
        arguments=[
            f'{arm_id_str}_gripper_controller',
            '--controller-manager', controller_manager_name_str,
            *spawner_param_args,
            '--activate',
            '--controller-manager-timeout', '120.0',
        ],
        output='screen',
        condition=gripper_controller_condition,
    )
    nodes.append(
        LogInfo(
            msg=(
                f"[controllers.launch] Spawning controller '{arm_id_str}_gripper_controller' "
                f"(controller_manager={controller_manager_name_str}, config={ros_controllers_path})"
            ),
            condition=gripper_controller_condition,
        )
    )
    
    # Franka robot state broadcaster (only for real hardware)
    # Franka robot state broadcaster (only for real hardware; NOT used in Gazebo)
    if gazebo_str != 'true':
        franka_robot_state_broadcaster = Node(
            package='controller_manager',
            executable='spawner',
            name='spawner_franka_robot_state_broadcaster',
            arguments=[
                'franka_robot_state_broadcaster',
                '--controller-manager', controller_manager_name_str,
            ],
            output='screen',
            condition=UnlessCondition(use_fake_hardware),
        )
        nodes.append(
            LogInfo(
                msg=(
                    "[controllers.launch] Spawning controller 'franka_robot_state_broadcaster' "
                    f"(controller_manager={controller_manager_name_str}, config={ros_controllers_path})"
                ),
                condition=UnlessCondition(use_fake_hardware),
            )
        )
        nodes.append(franka_robot_state_broadcaster)

    # Add all controller spawner nodes
    # Note: For Gazebo, parent launch file should handle event sequencing
    # (spawn robot -> controllers). This component just returns the nodes.
    nodes.extend([
        load_arm_controller,
        load_gripper_controller,
    ])
    
    return nodes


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
            description='Launch with or without gripper (Note: fails with fake hardware - use false)'
        ),
        DeclareLaunchArgument(
            'use_fake_hardware',
            default_value='true',
            description='Use fake hardware (affects which broadcasters are spawned)'
        ),
        DeclareLaunchArgument(
            'gazebo',
            default_value='false',
            description='Using Gazebo simulation (affects controller config selection)'
        ),
        DeclareLaunchArgument(
            'robot_description_content',
            default_value='',
            description='Robot description content (required for ros2_control node)'
        ),
        DeclareLaunchArgument(
            'controller_manager_name',
            default_value='/controller_manager',
            description='Controller manager namespace (default: /controller_manager)'
        ),
    ]
    
    # Generate controller nodes
    controller_launcher = OpaqueFunction(function=generate_controller_nodes)
    
    return LaunchDescription(declared_arguments + [controller_launcher])
