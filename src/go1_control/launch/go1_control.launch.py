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
        DeclareLaunchArgument('request_telemetry', default_value='true',
                              description='стартовый пакет mode=0, пока MCU молчит (только при enable_motion)'),
        DeclareLaunchArgument('yaw_hold', default_value='false',
                              description='удержание курса по IMU на прямой (vx > 0, wz = 0)'),
        DeclareLaunchArgument('wz_trim', default_value='0.05',
                              description='добавка к wz при ходьбе вперёд, рад/с (+ влево)'),
        DeclareLaunchArgument('io_rate_hz', default_value='200.0',
                              description='частота обмена с MCU, Гц (политика всегда 50 Гц)'),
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
                'request_telemetry': ParameterValue(LaunchConfiguration('request_telemetry'),
                                                    value_type=bool),
                'io_rate_hz': ParameterValue(LaunchConfiguration('io_rate_hz'), value_type=float),
                'wz_trim': ParameterValue(LaunchConfiguration('wz_trim'), value_type=float),
                'yaw_hold.enabled': ParameterValue(LaunchConfiguration('yaw_hold'), value_type=bool),
            },
        ],
    )
    return LaunchDescription(args + [node])
