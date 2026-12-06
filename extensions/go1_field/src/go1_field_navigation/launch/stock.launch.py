from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('local_ip'),
        # ТЗ п. 4.1: драйвер штатной походки принимает geometry_msgs/Twist из /cmd_vel.
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        Node(package='go1_field_navigation', executable='navigation_velocity_gate',
             remappings=[('/go1_field/nav_velocity', LaunchConfiguration('cmd_vel_topic'))]),
        Node(package='go1_field_navigation', executable='stock_driver',output='screen',
             parameters=[{'local_ip':LaunchConfiguration('local_ip')}])])
