from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_share_directory
import os
import yaml

def generate_move_group_node(context, *args, **kwargs):
    """Generate move_group node with resolved LaunchConfiguration values."""
    arm_id = LaunchConfiguration("arm_id")
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_description_content = LaunchConfiguration("robot_description_content")
    robot_description_semantic_content = LaunchConfiguration("robot_description_semantic_content")
    
    # Resolve LaunchConfiguration to actual string values
    arm_id_str = context.perform_substitution(arm_id)
    use_sim_time_str = context.perform_substitution(use_sim_time)
    
    # Use shared robot_description from robot_description.launch.py
    robot_description = {'robot_description': ParameterValue(robot_description_content, value_type=str)}
    robot_description_semantic = {'robot_description_semantic': ParameterValue(robot_description_semantic_content, value_type=str)}
    
    # Base OMPL pipeline skeleton (will be merged with vendor-specific settings if available)
    ompl_planning_pipeline_config = {
        "planning_pipelines": ["ompl"],
        "ompl": {
            "planning_plugins": ["ompl_interface/OMPLPlanner"],
            "request_adapters": [
                "default_planning_request_adapters/ResolveConstraintFrames",
                "default_planning_request_adapters/ValidateWorkspaceBounds",
                "default_planning_request_adapters/CheckStartStateBounds",
                "default_planning_request_adapters/CheckStartStateCollision",
            ],
            "response_adapters": [
                "default_planning_response_adapters/AddTimeOptimalParameterization",
                "default_planning_response_adapters/ValidateSolution",
                "default_planning_response_adapters/DisplayMotionPath",
            ],
            "start_state_max_bounds_error": 0.1,
        },
    }
    
    # Load MoveIt controllers configuration
    controllers_yaml_path = os.path.join(
        get_package_share_directory('my_moveit'),
        'config',
        f'{arm_id_str}_controllers.yaml'
    )
    with open(controllers_yaml_path, 'r') as f:
        moveit_controllers = yaml.safe_load(f)
    
    moveit_simple_controllers = {
        'moveit_simple_controller_manager': moveit_controllers,
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
    }
    
    # Trajectory execution parameters
    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }

    # Load kinematics: try vendor franka_fr3_moveit_config first, fallback to franka_description
    kinematics_yaml = {}
    try:
        # Try vendor MoveIt config package first
        franka_moveit_share = get_package_share_directory('franka_fr3_moveit_config')
        kin_path = os.path.join(franka_moveit_share, 'config', 'kinematics.yaml')
        if os.path.isfile(kin_path):
            with open(kin_path, 'r') as f:
                kinematics_yaml = yaml.safe_load(f) or {}
                print(f"✓ Loaded kinematics from vendor: {kin_path}")
    except Exception:
        # Fallback to franka_description if vendor config not available
        try:
            franka_desc_share = get_package_share_directory('franka_description')
            kin_path = os.path.join(franka_desc_share, 'robots', arm_id_str, 'kinematics.yaml')
            if os.path.isfile(kin_path):
                with open(kin_path, 'r') as f:
                    kinematics_yaml = yaml.safe_load(f) or {}
                    print(f"✓ Loaded kinematics from franka_description: {kin_path}")
        except Exception:
            kinematics_yaml = {}
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # Load joint limits from my_moveit config
    # MoveIt requires acceleration limits for AddTimeOptimalParameterization adapter
    robot_description_planning = {}
    try:
        my_moveit_share = get_package_share_directory('my_moveit')
        joint_limits_path = os.path.join(my_moveit_share, 'config', 'joint_limits.yaml')
        if os.path.isfile(joint_limits_path):
            with open(joint_limits_path, 'r') as f:
                joint_limits_yaml = yaml.safe_load(f) or {}
                # The joint_limits.yaml already has the correct MoveIt format
                robot_description_planning = {'robot_description_planning': joint_limits_yaml}
                num_joints = len(joint_limits_yaml.get('joint_limits', {}))
                print(f"✓ Loaded joint limits for {num_joints} joints from {joint_limits_path}")
        else:
            print(f"✗ Warning: joint_limits.yaml not found at {joint_limits_path}")
    except Exception as e:
        print(f"✗ Warning: Could not load joint limits: {e}")
        robot_description_planning = {}

    # Merge vendor OMPL planning config if available (ompl_planning.yaml)
    # This includes planner_configs (available planners) and per-group settings
    try:
        franka_moveit_share = get_package_share_directory('franka_fr3_moveit_config')
        ompl_vendor_path = os.path.join(franka_moveit_share, 'config', 'ompl_planning.yaml')
        if os.path.isfile(ompl_vendor_path):
            with open(ompl_vendor_path, 'r') as f:
                ompl_vendor_yaml = yaml.safe_load(f) or {}
                # Merge planner_configs and group-specific settings
                # Structure: {planner_configs: {...}, panda_arm: {...}, panda_arm_hand: {...}}
                for key, value in ompl_vendor_yaml.items():
                    if isinstance(value, dict):
                        ompl_planning_pipeline_config['ompl'][key] = value
                print(f"✓ Merged OMPL vendor config from {ompl_vendor_path}")
    except Exception as e:
        print(f"✗ Warning: Could not load OMPL vendor config: {e}")
        pass

    parameters_list = [
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        robot_description_planning if robot_description_planning else {},
        ompl_planning_pipeline_config,
        moveit_simple_controllers,
        trajectory_execution,
        {"use_sim_time": use_sim_time_str == "true"}
    ]

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=parameters_list,
    )

    return [move_group_node]

def generate_launch_description():
    arm_id_arg = DeclareLaunchArgument(
        "arm_id",
        default_value="fr3",
        description="Robot arm ID (for future multi-robot support)",
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation time",
    )
    
    robot_description_content_arg = DeclareLaunchArgument(
        "robot_description_content",
        default_value="",
        description="Robot URDF content (computed by robot_description.launch.py)",
    )
    
    robot_description_semantic_content_arg = DeclareLaunchArgument(
        "robot_description_semantic_content",
        default_value="",
        description="Robot SRDF content (computed by robot_description.launch.py)",
    )

    move_group_launcher = OpaqueFunction(function=generate_move_group_node)

    return LaunchDescription([
        arm_id_arg,
        use_sim_time_arg,
        robot_description_content_arg,
        robot_description_semantic_content_arg,
        move_group_launcher,
    ])
