from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    Command,
    PathJoinSubstitution,
    FindExecutable,
)
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_nodes(context, *args, **kwargs):
    """Generate launch nodes with shared robot_description."""
    arm_id = LaunchConfiguration('arm_id')
    load_gripper = LaunchConfiguration('load_gripper')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    gazebo = LaunchConfiguration('gazebo')
    
    # Build robot_description ONCE - shared by both components
    # This avoids duplicate xacro calls
    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([
            FindPackageShare('franka_description'),
            'robots',
            arm_id,
            [arm_id, '.urdf.xacro']
        ]),
        ' hand:=', load_gripper,
        ' gazebo:=', gazebo,
        ' robot_ip:=192.168.1.123',
        ' use_fake_hardware:=', use_fake_hardware,
        ' fake_sensor_commands:=false',
        ' ros2_control:=true',
        ' moveit_gazebo:=false',
    ])
    
    # 1) Include robot_description component
    # Note: This component will compute robot_description internally,
    # but we could enhance it to accept robot_description_content as input
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('lxv_bringup'),
                'launch',
                'components',
                'robot_description.launch.py',
            ])
        ),
        launch_arguments={
            'arm_id': arm_id,
            'robot_ip': '192.168.1.123',
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'fake_sensor_commands': 'false',
            'gazebo': gazebo,
            'joint_states_topic': '/franka/joint_states',
        }.items(),
    )
    
    # 2) Include controllers component with the shared robot_description
    controllers_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('lxv_bringup'),
                'launch',
                'components',
                'controllers.launch.py',
            ])
        ),
        launch_arguments={
            'arm_id': arm_id,
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'gazebo': gazebo,
            'robot_description_content': robot_description_content,
            'controller_manager_name': '/controller_manager',
        }.items(),
    )
    
    return [robot_description_launch, controllers_launch]

def generate_launch_description():
    # Declare arguments
    arm_id_arg = DeclareLaunchArgument(
        'arm_id',
        default_value='fr3',
        description='Robot arm ID (fer or fr3)'
    )
    
    load_gripper_arg = DeclareLaunchArgument(
        'load_gripper',
        default_value='false',  # Default false for fake hardware testing
        description='Launch with or without gripper (gripper fails with fake hardware)'
    )
    
    use_fake_hardware_arg = DeclareLaunchArgument(
        'use_fake_hardware',
        default_value='true',
        description='Use fake hardware'
    )
    
    gazebo_arg = DeclareLaunchArgument(
        'gazebo',
        default_value='false',
        description='Running in Gazebo simulation (enables gripper finger joints)'
    )
    
    # Generate nodes
    launch_nodes = OpaqueFunction(function=generate_launch_nodes)
    
    return LaunchDescription([
        arm_id_arg,
        load_gripper_arg,
        use_fake_hardware_arg,
        gazebo_arg,
        launch_nodes,
    ])
