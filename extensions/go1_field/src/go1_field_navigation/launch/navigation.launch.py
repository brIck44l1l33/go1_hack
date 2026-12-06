from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import math


def start(context):
    share = Path(get_package_share_directory('go1_field_navigation'))
    value = lambda key: LaunchConfiguration(key).perform(context)
    map_file = Path(value('map')).expanduser().resolve()
    spec = yaml.safe_load(map_file.read_text())
    if not (map_file.parent / spec['image']).is_file():
        raise ValueError('Missing map image referenced by ' + str(map_file))
    gait = value('gait')
    if gait not in ('rl', 'stock'):
        raise ValueError('gait must be rl or stock')
    config = str(share/('config/navigation.yaml' if gait == 'rl' else 'config/navigation_stock.yaml'))
    # Обе походки слушают /cmd_vel (одновременно работает только один драйвер приводов).
    cmd_topic = value('cmd_vel_topic') or '/cmd_vel'
    nodes = []
    frame = value('laser_frame')
    if value('use_lidar').lower() == 'true':
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('go1_lidar'))/'launch/lidar.launch.py')),
            launch_arguments={'frame_id':frame,'scan_topic':value('scan_topic')}.items()))
    mount = value('laser_mount')
    if mount:
        xyzrpy = [float(v) for v in mount.split(',')]
        if len(xyzrpy) != 6 or not all(math.isfinite(v) for v in xyzrpy):
            raise ValueError('laser_mount requires x,y,z,roll,pitch,yaw (metres/radians)')
        args = []
        for key, v in zip(('x','y','z','roll','pitch','yaw'),xyzrpy):
            args.extend(['--'+key,str(v)])
        nodes.append(Node(package='tf2_ros',executable='static_transform_publisher',
            arguments=args+['--frame-id','base_link','--child-frame-id',frame]))
    nodes.append(Node(package='go1_mapping',executable='scan_adapter',
        parameters=[{'laser_frame':frame, 'latch_on_fault': False}],
        remappings=[('/scan',value('scan_topic'))]))
    if value('odometry').lower()=='true':
        nodes.append(Node(package='rf2o_laser_odometry',executable='rf2o_laser_odometry_node',
            parameters=[{'laser_scan_topic':'/mapping/scan','odom_topic':'/odom','base_frame_id':'base_link',
                         'odom_frame_id':'odom','publish_tf':True,'freq':20.0,'init_pose_from_topic':''}]))
    managed = []
    def add(pkg, exe, name, extra=None, remaps=()):
        managed.append(name)
        nodes.append(Node(package=pkg, executable=exe, name=name, output='screen',
                          parameters=[config, extra or {}], remappings=list(remaps)))
    add('nav2_map_server','map_server','map_server',{'yaml_filename':str(map_file)})
    amcl_extra = {}
    if value('initial_pose'):
        # Старт с известной позы (обычно та же точка, откуда снимали карту): x,y,yaw (м, м, рад).
        x0, y0, yaw0 = [float(v) for v in value('initial_pose').split(',')]
        amcl_extra = {'set_initial_pose': True, 'initial_pose.x': x0, 'initial_pose.y': y0,
                      'initial_pose.z': 0.0, 'initial_pose.yaw': yaw0}
    add('nav2_amcl','amcl','amcl', amcl_extra)
    add('nav2_planner','planner_server','planner_server')
    add('nav2_controller','controller_server','controller_server',
        remaps=[('cmd_vel',cmd_topic)])
    add('nav2_bt_navigator','bt_navigator','bt_navigator',{
        'default_nav_to_pose_bt_xml':str(share/'config/navigate.xml'),
        'default_nav_through_poses_bt_xml':str(share/'config/through.xml')})
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='navigation_lifecycle',parameters=[{'autostart':True,'node_names':managed}]))
    if value('mission').lower()=='true':
        # Обход: цель из RViz (/mission/final_goal) -> точки обследования -> финальная поза.
        nodes.append(Node(package='go1_field_mission', executable='mission_runner',
            name='mission_runner', output='screen',
            parameters=[{'waypoints_file': value('waypoints')}]))
    if value('rviz').lower()=='true':
        nodes.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'rviz/navigation.rviz')]))
    return nodes


def generate_launch_description():
    # gait:=rl    — наша RL-походка: navigation.yaml (RPP); /cmd_vel читает go1_control (режим n телеуправления);
    # gait:=stock — штатная: navigation_stock.yaml (DWB, лимиты шлюза 0.2/0.1/0.3); /cmd_vel читает stock_driver.
    # cmd_vel_topic — другой топик скоростей Nav2 (пусто = /cmd_vel).
    defaults={'odometry':'true','rviz':'false','use_lidar':'false','scan_topic':'/scan',
              'laser_frame':'base_laser','laser_mount':'','gait':'rl','cmd_vel_topic':'',
              'initial_pose':'','mission':'true','waypoints':''}
    return LaunchDescription([DeclareLaunchArgument('map'), *[
        DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],OpaqueFunction(function=start)])
