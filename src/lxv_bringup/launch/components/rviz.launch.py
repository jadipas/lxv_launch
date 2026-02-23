from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

import os
from ament_index_python.packages import get_package_share_directory


def generate_rviz_node(context, *args, **kwargs):
    arm_id = LaunchConfiguration("arm_id")
    rviz_config = LaunchConfiguration("rviz_config")
    use_sim_time = LaunchConfiguration("use_sim_time")
    with_moveit = LaunchConfiguration("with_moveit")
    robot_description_content = LaunchConfiguration("robot_description_content")
    robot_description_semantic_content = LaunchConfiguration("robot_description_semantic_content")

    # Resolve LaunchConfigurations
    arm_id_str = context.perform_substitution(arm_id)
    rviz_config_str = context.perform_substitution(rviz_config)
    use_sim_time_str = context.perform_substitution(use_sim_time)
    with_moveit_str = context.perform_substitution(with_moveit)
    
    # Use shared robot_description from robot_description.launch.py
    robot_description = {'robot_description': ParameterValue(robot_description_content, value_type=str)}
    robot_description_semantic = {'robot_description_semantic': ParameterValue(robot_description_semantic_content, value_type=str)}

    # NOTE: Removed MoveItConfigsBuilder usage to avoid implicit SRDF/URDF file inference.
    # RViz will rely solely on provided robot_description and robot_description_semantic parameters.

    # Choose RViz config based on user input and with_moveit flag
    if rviz_config_str:
        # User provided a config file - use it
        selected_rviz = rviz_config_str
    else:
        # No user config - choose based on with_moveit
        if with_moveit_str == "true":
            # MoveIt enabled - use moveit.rviz from lxv_bringup package
            selected_rviz = os.path.join(
                get_package_share_directory("lxv_bringup"),
                "rviz",
                "moveit.rviz"
            )
        else:
            # MoveIt disabled - use base.rviz from lxv_bringup package
            selected_rviz = os.path.join(
                get_package_share_directory("lxv_bringup"),
                "rviz",
                "base.rviz"
            )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", selected_rviz],
        parameters=[robot_description, robot_description_semantic, {"use_sim_time": use_sim_time_str == "true"}],
    )

    nodes = [rviz_node]

    return nodes


def generate_launch_description():
    arm_id_arg = DeclareLaunchArgument(
        "arm_id",
        default_value="fr3",
        description="Robot arm ID",
    )

    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value="",
        description="Optional RViz config file (otherwise auto-selects base.rviz or moveit.rviz based on with_moveit flag)",
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation time",
    )

    with_moveit_arg = DeclareLaunchArgument(
        "with_moveit",
        default_value="false",
        description="Launch MoveIt move_group alongside RViz (requires robot_description and controllers to be running)",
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

    rviz_launcher = OpaqueFunction(function=generate_rviz_node)

    return LaunchDescription([
        arm_id_arg,
        rviz_config_arg,
        use_sim_time_arg,
        with_moveit_arg,
        robot_description_content_arg,
        robot_description_semantic_content_arg,
        rviz_launcher,
    ])
