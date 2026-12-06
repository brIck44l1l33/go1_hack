"""Контейнер «камера» на головном Jetson: RealSense D435 (передняя) + ArUco + накопитель ID.

Боковые камеры публикуются драйверами go1_cameras на корпусных Jetson (.14/.15);
детектор берёт все три потока: /camera/{left,front,right}/image_raw/compressed.

    ros2 launch go1_aruco_detector vision.launch.py dictionary:=DICT_4X4_50
Аргументы: enable_front (true), front_profile (640x480x15), front_jpeg_quality (80),
и все аргументы aruco.launch.py: dictionary, attempt_id, output_dir, mode, process_fps,
confirmations, opencv_threads, max_pending_age_ms. markers.json: /data/attempts/<attempt_id>/.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ARUCO_ARGS = {
    'dictionary': 'DICT_4X4_50',
    'attempt_id': 'AUTO',
    'output_dir': 'AUTO',
    'mode': 'single',
    'process_fps': '5.0',          # на Jetson Nano: 5 кадров/с на камеру, 15 всего
    'confirmations': '3',
    'opencv_threads': '1',
    'max_pending_age_ms': '350',
}


def front_camera(context):
    if LaunchConfiguration('enable_front').perform(context).lower() != 'true':
        return []
    quality = int(LaunchConfiguration('front_jpeg_quality').perform(context))
    return [Node(
        package='realsense2_camera', executable='realsense2_camera_node',
        namespace='front', name='front', output='screen',
        parameters=[{
            'camera_name': 'front',
            'enable_color': True,
            'enable_depth': False,
            'enable_infra1': False,
            'enable_infra2': False,
            'enable_gyro': False,
            'enable_accel': False,
            'pointcloud.enable': False,
            'align_depth.enable': False,
            'rgb_camera.profile': LaunchConfiguration('front_profile').perform(context),
            '.color.image_raw.format': 'jpeg',
            '.color.image_raw.jpeg_quality': quality,
        }],
        remappings=[
            ('/front/color/image_raw', '/camera/front/image_raw'),
            ('/front/color/image_raw/compressed', '/camera/front/image_raw/compressed'),
            ('/front/color/camera_info', '/camera/front/camera_info'),
        ])]


def generate_launch_description():
    aruco = PathJoinSubstitution([FindPackageShare('go1_aruco_detector'), 'launch', 'aruco.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('enable_front', default_value='true'),
        DeclareLaunchArgument('front_profile', default_value='640x480x15'),
        DeclareLaunchArgument('front_jpeg_quality', default_value='80'),
        *[DeclareLaunchArgument(k, default_value=v) for k, v in ARUCO_ARGS.items()],
        OpaqueFunction(function=front_camera),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(aruco),
            launch_arguments={k: LaunchConfiguration(k) for k in ARUCO_ARGS}.items()),
    ])
