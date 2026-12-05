import os
import re
from datetime import datetime, timezone

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_aruco(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    dictionary = arg('dictionary')
    attempt_id = arg('attempt_id')
    output_dir = arg('output_dir')

    if attempt_id in ('AUTO', 'UNSET', ''):
        attempt_id = datetime.now(timezone.utc).strftime(
            'attempt_%Y%m%d_%H%M%S_%f'
        )

    if output_dir in ('AUTO', 'UNSET', ''):
        output_dir = os.path.join(
            '/data/attempts', attempt_id
        )
    mode = arg('mode')

    process_fps = float(arg('process_fps'))
    confirmations = int(arg('confirmations'))
    opencv_threads = int(arg('opencv_threads'))
    max_pending_age_ms = int(arg('max_pending_age_ms'))

    dictionaries = {
        'DICT_{}X{}_{}'.format(n, n, size)
        for n in (4, 5, 6, 7)
        for size in (50, 100, 250, 1000)
    }
    dictionaries.add('DICT_ARUCO_ORIGINAL')

    if dictionary not in dictionaries:
        raise ValueError('Set a supported ArUco dictionary')

    if attempt_id == 'UNSET' or not re.fullmatch(
            r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', attempt_id):
        raise ValueError('Set a valid attempt_id')

    if not os.path.isabs(output_dir):
        raise ValueError('Set an absolute output_dir')

    if os.path.exists(output_dir):
        raise ValueError('Attempt output_dir already exists')

    if mode not in ('single', 'dual', 'adaptive'):
        raise ValueError('Invalid ArUco mode')

    if not 0.0 < process_fps <= 30.0:
        raise ValueError('Invalid process_fps')

    if (confirmations < 1 or opencv_threads < 1
            or max_pending_age_ms < 0):
        raise ValueError('Invalid ArUco processing parameters')

    collector = Node(
        package='go1_perception',
        executable='marker_collector',
        name='marker_collector',
        parameters=[{
            'attempt_id': attempt_id,
            'output_dir': output_dir,
            'confirmations': confirmations,
        }],
        output='screen'
    )

    detector = Node(
        package='go1_aruco_detector',
        executable='aruco_detector',
        name='aruco_detector',
        parameters=[{
            'dictionary': dictionary,
            'mode': mode,
            'process_fps': process_fps,
            'opencv_threads': opencv_threads,
            'max_pending_age_ms': max_pending_age_ms,
        }],
        output='screen'
    )

    return [collector, detector]


def generate_launch_description():
    defaults = {
        'dictionary': 'DICT_4X4_50',
        'attempt_id': 'AUTO',
        'output_dir': 'AUTO',
        'mode': 'single',
        'process_fps': '10.0',
        'confirmations': '3',
        'opencv_threads': '1',
        'max_pending_age_ms': '350',
    }

    return LaunchDescription([
        *[
            DeclareLaunchArgument(name, default_value=value)
            for name, value in defaults.items()
        ],
        OpaqueFunction(function=launch_aruco),
    ])
