"""Разработка: go1_control в сухом прогоне (моторам ничего не отправляется).

Боевой запуск — контейнер go1_control (см. src/go1_control/RUNBOOK.md).
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('go1_control'), 'launch', 'go1_control.launch.py'])),
            launch_arguments={'enable_motion': 'false'}.items()),
    ])
