"""Запуск go1_control: RL-политика на реальном Go1 Pro через форк FreeDog."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = FindPackageShare('go1_control')
    args = [
        DeclareLaunchArgument('params', default_value=PathJoinSubstitution([share, 'config', 'go1_control.yaml'])),
        DeclareLaunchArgument('model_dir', default_value=PathJoinSubstitution([share, 'models'])),
        DeclareLaunchArgument('enable_motion', default_value='false',
                              description='true — реально отправлять команды приводам'),
        DeclareLaunchArgument('local_ip', default_value='192.168.123.16'),
        DeclareLaunchArgument('command_source', default_value='topic'),
        DeclareLaunchArgument('stand_only', default_value='false',
                              description='true — после подъёма только держать стойку, без политики'),
    ]
    model_dir = LaunchConfiguration('model_dir')
    node = Node(
        package='go1_control',
        executable='go1_control_node',
        name='go1_control',
        output='screen',
        emulate_tty=True,
        parameters=[
            LaunchConfiguration('params'),
            {
                'deploy_config': PathJoinSubstitution([model_dir, 'deploy.yaml']),
                'policy_path': PathJoinSubstitution([model_dir, 'policy.onnx']),
                'enable_motion': ParameterValue(LaunchConfiguration('enable_motion'), value_type=bool),
                'local_ip': LaunchConfiguration('local_ip'),
                'command_source': LaunchConfiguration('command_source'),
                'stand_only': ParameterValue(LaunchConfiguration('stand_only'), value_type=bool),
            },
        ],
    )
    return LaunchDescription(args + [node])
