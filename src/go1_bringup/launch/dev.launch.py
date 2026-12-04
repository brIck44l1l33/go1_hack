from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='go1_control', executable='command_gate',
             parameters=[{'source': 'disabled'}], output='screen'),
    ])
