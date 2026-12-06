from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'side': ('left', str), 'source': ('sdk', str),
        'device_node': ('0', int), 'eye': ('left', str),
        'capture_width': ('1856', int), 'capture_height': ('800', int),
        'capture_fps': ('30', int), 'publish_fps': ('10.0', float),
        'jpeg_quality': ('85', int), 'output_width': ('0', int),
        'output_height': ('0', int), 'timestamp_mode': ('sdk', str),
        'reliable': ('false', bool), 'verify_position': ('true', bool),
        'test_file': ('', str),
    }
    args = [DeclareLaunchArgument(k, default_value=v[0]) for k, v in defaults.items()]
    params = {k: ParameterValue(LaunchConfiguration(k), value_type=v[1]) for k, v in defaults.items()}
    params['camera_name'] = params.pop('side')
    return LaunchDescription(args + [Node(
        package='go1_cameras', executable='camera_node',
        name=['go1_camera_', LaunchConfiguration('side')],
        parameters=[params], output='screen')])
