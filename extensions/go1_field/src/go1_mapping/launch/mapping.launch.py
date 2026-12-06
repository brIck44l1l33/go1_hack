import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)
    def boolean(name):
        value = get(name).lower()
        if value not in ('true', 'false'):
            raise ValueError(name + ' must be true or false')
        return value == 'true'
    mode = get('odom_source')
    if mode not in ('rf2o', 'external'):
        raise ValueError('odom_source must be rf2o or external')
    frames = {name: get(name) for name in ('base_frame', 'laser_frame', 'odom_frame', 'map_frame')}
    if any(not f or f.startswith('/') or any(c.isspace() for c in f) for f in frames.values()):
        raise ValueError('Frame names must be nonempty and have no leading slash/whitespace')
    if len(set(frames.values())) != 4:
        raise ValueError('Use four distinct frame names')
    static_arg = get('publish_laser_tf').lower()
    if static_arg not in ('auto', 'true', 'false'):
        raise ValueError('publish_laser_tf must be auto, true or false')
    static = mode == 'rf2o' if static_arg == 'auto' else static_arg == 'true'
    sim = boolean('use_sim_time')
    if sim and boolean('use_lidar'):
        raise ValueError('Live go1_lidar uses wall clock; disable it for bag playback')
    raw, prepared = get('scan_topic'), get('prepared_scan_topic')
    if raw == prepared:
        raise ValueError('Input and prepared scan topics must differ')
    common = {'use_sim_time': sim}
    actions = []
    if boolean('use_lidar'):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('go1_lidar'), 'launch', 'lidar.launch.py')),
            launch_arguments={'frame_id': frames['laser_frame'], 'scan_topic': raw,
                              'bins': '360'}.items()))
    if static:
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
            name='mapping_laser_tf', output='screen', parameters=[common], arguments=[
                '--x', get('laser_x'), '--y', get('laser_y'), '--z', get('laser_z'),
                '--yaw', get('laser_yaw'), '--pitch', '0', '--roll', '0',
                '--frame-id', frames['base_frame'], '--child-frame-id', frames['laser_frame']]))
    actions.append(Node(package='go1_mapping', executable='scan_adapter', output='screen',
        parameters=[common, {'laser_frame': frames['laser_frame'],
            'scan_timeout': float(get('scan_timeout'))}],
        remappings=[('/scan', raw), ('/mapping/scan', prepared)]))
    if mode == 'rf2o':
        actions.append(Node(package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node', name='rf2o_laser_odometry',
            output='screen', parameters=[common, {
                'laser_scan_topic': prepared, 'odom_topic': '/odom_lidar',
                'base_frame_id': frames['base_frame'], 'odom_frame_id': frames['odom_frame'],
                'publish_tf': True, 'init_pose_from_topic': '', 'freq': 20.0}],
            arguments=['--ros-args', '--log-level', 'warn']))
    actions.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', output='screen', parameters=[get('slam_params_file'), common, {
            'base_frame': frames['base_frame'], 'odom_frame': frames['odom_frame'],
            'map_frame': frames['map_frame'], 'scan_topic': prepared}]))
    return actions


def generate_launch_description():
    defaults = {
        'use_lidar': 'false', 'use_sim_time': 'false', 'odom_source': 'rf2o',
        'scan_topic': '/scan', 'prepared_scan_topic': '/mapping/scan',
        'laser_frame': 'base_laser', 'base_frame': 'mapping_base',
        'odom_frame': 'odom_lidar', 'map_frame': 'map', 'publish_laser_tf': 'auto',
        'laser_x': '0.0', 'laser_y': '0.0', 'laser_z': '0.0', 'laser_yaw': '0.0',
        'scan_timeout': '1.5',
        'slam_params_file': os.path.join(get_package_share_directory('go1_mapping'),
                                        'config', 'slam.yaml'),
    }
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v)
                              for k, v in defaults.items()] + [OpaqueFunction(function=setup)])
