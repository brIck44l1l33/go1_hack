import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('frame_id', default_value=os.getenv('LIDAR_FRAME', 'base_laser')),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('bins', default_value='360'),
        Node(package='go1_lidar', executable='lidar', output='screen',
             parameters=[{
                 'frame_id': ParameterValue(LaunchConfiguration('frame_id'), value_type=str),
                 'bins': ParameterValue(LaunchConfiguration('bins'), value_type=int),
             }],
             remappings=[('/scan', LaunchConfiguration('scan_topic'))]),
    ])
