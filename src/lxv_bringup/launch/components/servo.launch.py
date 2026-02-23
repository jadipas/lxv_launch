from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

import os
import yaml


def generate_servo_node(context, *args, **kwargs):
    arm_id = LaunchConfiguration("arm_id")
    arm_group = LaunchConfiguration("arm_group")
    use_sim_time = LaunchConfiguration("use_sim_time")
    joint_topic = LaunchConfiguration("joint_topic")
    servo_config = LaunchConfiguration("servo_config")
    robot_description_content = LaunchConfiguration("robot_description_content")
    robot_description_semantic_content = LaunchConfiguration("robot_description_semantic_content")

    arm_id_str = context.perform_substitution(arm_id)
    arm_group_str = context.perform_substitution(arm_group)
    use_sim_time_str = context.perform_substitution(use_sim_time)
    joint_topic_str = context.perform_substitution(joint_topic)
    servo_config_str = context.perform_substitution(servo_config)

    if not servo_config_str:
        servo_config_str = os.path.join(
            get_package_share_directory("lxv_bringup"),
            "config",
            "servo.yaml",
        )

    servo_yaml = {}
    if os.path.isfile(servo_config_str):
        with open(servo_config_str, "r") as f:
            servo_yaml = yaml.safe_load(f) or {}

    servo_yaml["move_group_name"] = arm_group_str
    servo_yaml["joint_topic"] = joint_topic_str
    servo_yaml["command_out_topic"] = f"/{arm_id_str}_arm_controller/joint_trajectory"

    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}
    robot_description_semantic = {"robot_description_semantic": ParameterValue(robot_description_semantic_content, value_type=str)}

    robot_description_kinematics = {}
    try:
        lxv_bringup_share = get_package_share_directory("lxv_bringup")
        kin_path = os.path.join(lxv_bringup_share, "config", "kinematics.yaml")
        if os.path.isfile(kin_path):
            with open(kin_path, "r") as f:
                robot_description_kinematics = {"robot_description_kinematics": yaml.safe_load(f) or {}}
    except Exception:
        robot_description_kinematics = {}

    robot_description_planning = {}
    try:
        lxv_bringup_share = get_package_share_directory("lxv_bringup")
        joint_limits_path = os.path.join(lxv_bringup_share, "config", "joint_limits.yaml")
        if os.path.isfile(joint_limits_path):
            with open(joint_limits_path, "r") as f:
                robot_description_planning = {"robot_description_planning": yaml.safe_load(f) or {}}
    except Exception:
        robot_description_planning = {}

    parameters_list = [
        {"moveit_servo": servo_yaml},
        {"planning_group_name": arm_group_str},
        {"update_period": float(servo_yaml.get("publish_period", 0.01))},
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        robot_description_planning,
        {"use_sim_time": use_sim_time_str == "true"},
    ]

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        output="screen",
        parameters=parameters_list,
    )

    return [servo_node]


def generate_launch_description():
    arm_id_arg = DeclareLaunchArgument(
        "arm_id",
        default_value="fr3",
        description="Robot arm ID",
    )
    arm_group_arg = DeclareLaunchArgument(
        "arm_group",
        default_value="fr3_arm",
        description="MoveIt planning group name",
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation time",
    )
    joint_topic_arg = DeclareLaunchArgument(
        "joint_topic",
        default_value="/joint_states",
        description="Joint states topic for Servo",
    )
    servo_config_arg = DeclareLaunchArgument(
        "servo_config",
        default_value="",
        description="Path to Servo YAML (defaults to lxv_bringup/config/servo.yaml)",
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

    servo_launcher = OpaqueFunction(function=generate_servo_node)

    return LaunchDescription([
        arm_id_arg,
        arm_group_arg,
        use_sim_time_arg,
        joint_topic_arg,
        servo_config_arg,
        robot_description_content_arg,
        robot_description_semantic_content_arg,
        servo_launcher,
    ])
