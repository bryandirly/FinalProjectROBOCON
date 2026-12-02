import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('simulasi-2025')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    default_model_path = os.path.join(pkg_share, 'description', 'diff_drive_description.urdf')
    default_rviz_config_path = os.path.join(pkg_share, 'rviz', 'navigation.rviz')
    world_path = os.path.join(pkg_share, 'worlds', 'my_world.sdf')
    bridge_config_path = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')
    models_path = os.path.join(pkg_share, 'models')
    worlds_path = os.path.join(pkg_share, 'worlds')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model')]),
        value_type=str,
    )

    # Ensure Gazebo Sim can resolve model://lapangan and local world assets
    set_gz_models_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=models_path,
    )
    set_gz_worlds_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=worlds_path,
    )

    # Launch Gazebo Sim (Jetty) via ros_gz_sim
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r ', LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # Spawn robot entity in Gazebo Sim from /robot_description
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'bot',
            '-topic', 'robot_description',
            '-x', '7.2',
            '-y', '-3.5',
            '-z', '0.2',
            '-Y', '-1.57',
        ],
        output='screen',
    )

    # Bridge Gazebo Sim topics <-> ROS 2 topics
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        parameters=[
            {'config_file': bridge_config_path},
            {'use_sim_time': use_sim_time},
        ],
        output='screen',
    )

    # Robot State Publisher (TF from URDF + /joint_states from Gazebo)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': use_sim_time},
        ],
        output='screen',
    )

    # RViz2 visualization
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    # Optional joystick node (enable with use_joy:=true when a gamepad is connected)
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_joy')),
    )

    # Optional keyboard teleop in xterm (enable with use_teleop:=true, or run in a 2nd terminal)
    teleop_twist_keyboard_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        prefix='xterm -e',
        condition=IfCondition(LaunchConfiguration('use_teleop')),
    )

    # Optional autonomous obstacle-avoidance node (enable with use_autodrive:=true)
    autodrive_node = Node(
        package='simulasi-2025',
        executable='autodrive.py',
        name='autodrive_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'target_x': ParameterValue(LaunchConfiguration('target_x'), value_type=float)},
            {'target_y': ParameterValue(LaunchConfiguration('target_y'), value_type=float)},
        ],
        condition=IfCondition(LaunchConfiguration('use_autodrive')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            name='model',
            default_value=default_model_path,
            description='Absolute path to robot urdf/xacro file',
        ),
        DeclareLaunchArgument(
            name='world',
            default_value=world_path,
            description='Absolute path to Gazebo world SDF file',
        ),
        DeclareLaunchArgument(
            name='rvizconfig',
            default_value=default_rviz_config_path,
            description='Absolute path to RViz2 config file',
        ),
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='true',
            description='Use simulation clock from Gazebo /clock',
        ),
        DeclareLaunchArgument(
            name='use_rviz',
            default_value='true',
            description='Launch RViz2 alongside Gazebo',
        ),
        DeclareLaunchArgument(
            name='use_autodrive',
            default_value='false',
            description='Launch autodrive_node automatically (set true for autonomous mode)',
        ),
        DeclareLaunchArgument(
            name='use_teleop',
            default_value='false',
            description='Launch teleop_twist_keyboard inside an xterm window',
        ),
        DeclareLaunchArgument(
            name='use_joy',
            default_value='false',
            description='Launch joy_node for physical joystick/gamepad control',
        ),
        DeclareLaunchArgument(
            name='target_x',
            default_value='-7.2',
            description='Target X coordinate for autodrive_node',
        ),
        DeclareLaunchArgument(
            name='target_y',
            default_value='3.5',
            description='Target Y coordinate for autodrive_node',
        ),
        set_gz_models_path,
        set_gz_worlds_path,
        gz_sim,
        robot_state_publisher_node,
        spawn_entity,
        gz_bridge,
        rviz_node,
        joy_node,
        teleop_twist_keyboard_node,
        autodrive_node,
    ])
