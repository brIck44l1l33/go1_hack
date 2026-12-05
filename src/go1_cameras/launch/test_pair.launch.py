from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='go1_cameras', executable='camera_node',
             name=f'go1_camera_{side}', output='screen',
             parameters=[{'camera_name': side, 'source': 'synthetic', 'publish_fps': 10.0}])
        for side in ('left', 'right')
    ])
