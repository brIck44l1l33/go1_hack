from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_camera(context):
    bag = LaunchConfiguration('rosbag_filename').perform(context)
    profile = LaunchConfiguration('rgb_profile').perform(context)
    quality = int(
        LaunchConfiguration('jpeg_quality').perform(context)
    )

    if not profile:
        profile = '0,0,0' if bag else '640x480x30'

    params = {
        'camera_name': 'front',
        'enable_color': True,
        'enable_depth': False,
        'enable_infra1': False,
        'enable_infra2': False,
        'pointcloud.enable': False,
        'align_depth.enable': False,
        'rgb_camera.profile': profile,
        '.color.image_raw.format': 'jpeg',
        '.color.image_raw.jpeg_quality': quality,
    }

    if bag:
        params['rosbag_filename'] = bag

    return [
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            namespace='front',
            name='front',
            parameters=[params],
            remappings=[
                ('/front/color/image_raw',
                 '/camera/front/image_raw'),
                ('/front/color/image_raw/compressed',
                 '/camera/front/image_raw/compressed'),
            ],
            output='screen',
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'rosbag_filename',
            default_value=''
        ),
        DeclareLaunchArgument(
            'rgb_profile',
            default_value=''
        ),
        DeclareLaunchArgument(
            'jpeg_quality',
            default_value='85'
        ),
        OpaqueFunction(function=launch_camera),
    ])
