"""Драйверы датчиков РЕАЛЬНОГО Go1: LDROBOT D500 и Intel RealSense D435.

ros2 launch go1_description real_sensors.launch.py lidar_port:=/dev/ttyUSB0

Запускать вместе с description.launch.py (robot_state_publisher с lidar:=true
rgbd_camera:=true sim:=false). Здесь НЕТ static_transform_publisher: положения
датчиков задаёт только URDF, иначе у кадров будет два издателя TF.

Нужны пакеты ldlidar_stl_ros2 (собрать из исходников) и realsense2_camera.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lc = LaunchConfiguration
    lidar = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='lidar_driver',
        output='screen',
        condition=IfCondition(lc('use_lidar')),
        parameters=[{
            # STL-19P говорит протоколом LD19 (UART 230400). Если драйвер не видит
            # данных, попробуйте LDLiDAR_LD06 или LDLiDAR_STL27L.
            'product_name': lc('lidar_product'),
            'topic_name': 'scan',
            'frame_id': 'lidar_link',          # = имя кадра в URDF
            'port_name': lc('lidar_port'),
            'port_baudrate': 230400,
            'laser_scan_dir': True,            # углы STL-19P по часовой -> ROS против часовой
            # Вырезать сектор, который закрывает голова/камера (градусы, 0° = перёд лидара).
            'enable_angle_crop_func': lc('lidar_crop'),
            'angle_crop_min': lc('lidar_crop_min'),
            'angle_crop_max': lc('lidar_crop_max'),
        }],
    )
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
        condition=IfCondition(lc('use_realsense')),
        launch_arguments={
            # Кадры драйвера: camera_link, camera_depth_optical_frame, camera_color_optical_frame.
            # camera_link совпадает с кадром из URDF — дерево TF смыкается в нём.
            'camera_namespace': 'camera',
            'camera_name': 'camera',
            'publish_tf': 'true',
            'enable_color': 'true',
            'enable_depth': lc('realsense_depth'),
            'enable_infra1': 'false',
            'enable_infra2': 'false',
            'enable_gyro': 'false',
            'enable_accel': 'false',
            'rgb_camera.color_profile': '640,480,15',
            'depth_module.depth_profile': '424,240,15',
            'align_depth.enable': 'false',
            'pointcloud.enable': lc('realsense_pointcloud'),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_product', default_value='LDLiDAR_LD19'),
        DeclareLaunchArgument('lidar_crop', default_value='false'),
        DeclareLaunchArgument('lidar_crop_min', default_value='135.0'),
        DeclareLaunchArgument('lidar_crop_max', default_value='225.0'),
        DeclareLaunchArgument('use_realsense', default_value='true'),
        DeclareLaunchArgument('realsense_depth', default_value='true'),
        DeclareLaunchArgument('realsense_pointcloud', default_value='false',
                              description='облако точек для Nav2 voxel layer (тяжело для Jetson Nano)'),
        lidar,
        realsense,
    ])
