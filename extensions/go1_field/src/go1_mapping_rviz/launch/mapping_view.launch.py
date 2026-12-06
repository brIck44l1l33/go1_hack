from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    view = PathJoinSubstitution([FindPackageShare('go1_mapping_rviz'), 'launch', 'view.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('use_lidar', default_value='false'),
        ExecuteProcess(cmd=['field', 'mapping', ['use_lidar:=', LaunchConfiguration('use_lidar')]],
                       output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(view)),
    ])
