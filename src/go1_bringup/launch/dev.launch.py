import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    front_camera_launch = os.path.join(
        os.path.dirname(__file__),
        'front_camera.launch.py'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_front_camera',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'front_rgb_profile',
            default_value='640x480x30'
        ),

        DeclareLaunchArgument(
            'front_jpeg_quality',
            default_value='85'
        ),

        Node(
            package='go1_control',
            executable='command_gate',
            parameters=[{'source': 'disabled'}],
            output='screen'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(front_camera_launch),
            condition=IfCondition(
                LaunchConfiguration('enable_front_camera')
            ),
            launch_arguments={
                'rgb_profile': LaunchConfiguration('front_rgb_profile'),
                'jpeg_quality': LaunchConfiguration('front_jpeg_quality'),
            }.items()
        ),
    ])
