"""Разработка: go1_control в сухом прогоне (моторам ничего не отправляется) + по желанию
передняя камера RealSense и ArUco.

Боевой запуск — отдельные контейнеры (см. TASK2.md и src/go1_control/RUNBOOK.md).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    front_camera_launch = os.path.join(
        os.path.dirname(__file__),
        'front_camera.launch.py'
    )

    aruco_launch = PathJoinSubstitution([
        FindPackageShare('go1_aruco_detector'),
        'launch',
        'aruco.launch.py'
    ])

    defaults = {
        'enable_front_camera': 'false',
        'front_rgb_profile': '640x480x30',
        'front_jpeg_quality': '85',

        'enable_aruco': 'false',
        'aruco_dictionary': 'DICT_4X4_50',
        'aruco_attempt_id': 'AUTO',
        'aruco_output_dir': 'AUTO',
        'aruco_mode': 'single',
        'aruco_process_fps': '10.0',
        'aruco_confirmations': '3',
        'aruco_opencv_threads': '1',
        'aruco_max_pending_age_ms': '350',
    }

    return LaunchDescription([
        *[
            DeclareLaunchArgument(name, default_value=value)
            for name, value in defaults.items()
        ],

        # Из main: go1_control в сухом прогоне вместо удалённого command_gate.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('go1_control'), 'launch', 'go1_control.launch.py'])),
            launch_arguments={'enable_motion': 'false'}.items()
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

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(aruco_launch),
            condition=IfCondition(
                LaunchConfiguration('enable_aruco')
            ),
            launch_arguments={
                name: LaunchConfiguration('aruco_' + name)
                for name in (
                    'dictionary',
                    'attempt_id',
                    'output_dir',
                    'mode',
                    'process_fps',
                    'confirmations',
                    'opencv_threads',
                    'max_pending_age_ms',
                )
            }.items()
        ),
    ])
