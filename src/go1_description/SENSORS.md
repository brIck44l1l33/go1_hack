# Лидар LDROBOT D500 и RealSense D435 в модели Go1

## Что добавлено

| Файл | Что внутри |
|---|---|
| `urdf/sensors/ld_d500_lidar.xacro` | макрос `ld_d500_lidar`: кадр `lidar_link`, корпус Ø39×33.5 мм, плагин Gazebo по паспорту STL-19P (0.03–12 м, 10 Гц, 500 точек за оборот) |
| `urdf/sensors/realsense_d435.xacro` | макрос `realsense_d435`: кадр `camera_link`; при `sim:=true` ещё оптические кадры и плагин глубинной камеры |
| `urdf/go1.urdf.xacro` | подключены оба датчика, добавлен `base_link`, положения вынесены в аргументы |
| `launch/description.launch.py` | новые аргументы `lidar_xyz`, `lidar_rpy`, `d435_xyz`, `d435_rpy` |
| `launch/real_sensors.launch.py` | драйверы `ldlidar_stl_ros2` и `realsense2_camera` с согласованными именами кадров и топиков |

Старые `hokuyo.xacro` и `front_rgbd_camera` не удалены, но больше не используются.

## Дерево TF

```
map ── odom ── trunk ─┬─ base_link                (= trunk, для Nav2 и slam_toolbox)
 (SLAM)  (одометрия)   ├─ imu_link
                       ├─ lidar_link              (URDF)          ← /scan
                       ├─ camera_link             (URDF)
                       │    ├─ camera_depth_frame ─ camera_depth_optical_frame   (драйвер RealSense)
                       │    └─ camera_color_frame ─ camera_color_optical_frame   (драйвер RealSense)
                       ├─ camera_left / camera_right / ... (штатные камеры Unitree)
                       └─ ноги
```

- Одометрия публикует **`odom → trunk`**: `trunk` — корень URDF.
- На реальном роботе в URDF только `trunk → camera_link`. Остальные кадры камеры публикует драйвер
  (`publish_tf:=true`). Если описать их и в URDF, у кадра будет два издателя TF.
- В `real_sensors.launch.py` нет `static_transform_publisher`. Пример запуска `ldlidar_stl_ros2`
  из его репозитория запускает свой `base_link → base_laser` — **его использовать нельзя**.

## Топики

| Топик | Тип | Частота | frame_id | Источник | Кто читает |
|---|---|---|---|---|---|
| `/scan` | sensor_msgs/LaserScan | 10 Гц | `lidar_link` | ldlidar_stl_ros2 | slam_toolbox, AMCL, костмапы Nav2, bag |
| `/camera/camera/color/image_raw` | sensor_msgs/Image | 15 Гц | `camera_color_optical_frame` | realsense2_camera | детектор ArUco |
| `/camera/camera/color/image_raw/compressed` | sensor_msgs/CompressedImage | 15 Гц | то же | image_transport | RViz, bag (обязателен по ТЗ) |
| `/camera/camera/color/camera_info` | sensor_msgs/CameraInfo | 15 Гц | то же | realsense2_camera | ArUco (поза метки) |
| `/camera/camera/depth/image_rect_raw` | sensor_msgs/Image | 15 Гц | `camera_depth_optical_frame` | realsense2_camera | по желанию: depthimage_to_laserscan |
| `/camera/camera/depth/color/points` | sensor_msgs/PointCloud2 | 15 Гц | `camera_depth_optical_frame` | при `realsense_pointcloud:=true` | по желанию: voxel layer Nav2 |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | — | — | robot_state_publisher, драйвер RealSense, одометрия | все |
| `/robot_description` | std_msgs/String | — | — | robot_state_publisher | RViz |

В симуляции (`sim:=true`) плагин публикует топики старой камеры: `/camera/image_raw`,
`/camera/depth/image_raw`, `/camera/points`. Узлы для реального робота настраивайте на имена из таблицы.

## Запуск на роботе

```bash
ros2 launch go1_description description.launch.py sim:=false lidar:=true rgbd_camera:=true \
    lidar_xyz:="0.0 0.0 0.095" d435_xyz:="0.275 0.0175 0.02"
ros2 launch go1_description real_sensors.launch.py lidar_port:=/dev/ttyUSB0
```

Нужные пакеты: `ldlidar_stl_ros2` (собрать из исходников; для STL-19P `product_name: LDLiDAR_LD19`, 230400)
и `realsense2_camera`. Лидару нужен доступ к `/dev/ttyUSB*`, камере — к USB (`--privileged` или `--device`).

## Параметры Nav2 и slam_toolbox

```yaml
slam_toolbox:
  ros__parameters:
    scan_topic: /scan
    base_frame: base_link      # или trunk — это один и тот же кадр
    odom_frame: odom
    map_frame: map
    max_laser_range: 8.0       # на тёмных поверхностях STL-19P видит ~8 м
    minimum_travel_distance: 0.1
    minimum_travel_heading: 0.1

# local_costmap / global_costmap
    robot_base_frame: base_link
    obstacle_layer:
      observation_sources: scan
      scan:
        topic: /scan
        data_type: LaserScan
        marking: true
        clearing: true
        obstacle_max_range: 4.0
        raytrace_max_range: 5.0
        max_obstacle_height: 2.0
# amcl
    base_frame_id: base_link
    scan_topic: scan
    laser_max_range: 8.0
```

**Плоскость лидара.** Луч идёт на высоте корпуса плюс `lidar_xyz.z`, на стоящем Go1 это ~0.35–0.40 м.
**Препятствия ниже этой высоты лидар не видит.** Если на полигоне низкие коробки, добавьте глубину
D435 в костмап: `depthimage_to_laserscan` → второй `LaserScan` или `realsense_pointcloud:=true` +
`voxel_layer` (на Jetson Nano тяжело, понизьте частоту).

## Как изменить положение датчиков

Положение задаётся относительно **`trunk`** — центра корпуса Go1: X вперёд, Y влево, Z вверх.
Ось вращения передних бёдер — x = +0.188 м, задних — x = −0.188 м. Верхняя крышка корпуса — z ≈ +0.057 м.

| Датчик | Какая точка | Аргумент |
|---|---|---|
| D500 | центр вращения лидара на высоте окна луча (≈ середина корпуса 33.5 мм) | `lidar_xyz:="x y z"` |
| D500 | направление метки 0° (стрелка на корпусе) | `lidar_rpy:="0 0 yaw"`: 0 — вперёд, 3.1416 — назад, 1.5708 — влево |
| D435 | центр **левого** ИК-объектива (если смотреть по направлению камеры). Он ~17.5 мм левее центра корпуса | `d435_xyz:="x y z"` |
| D435 | наклон | `d435_rpy:="0 pitch 0"`: pitch > 0 — вниз (0.26 рад ≈ 15°) |

Три способа задать положение, по убыванию удобства:
1. Аргументы запуска: `ros2 launch go1_description description.launch.py lidar_xyz:="0.02 0 0.10"`.
2. Значения по умолчанию в начале `urdf/go1.urdf.xacro` (`<xacro:arg name="lidar_xyz" ...>`).
   Здесь их стоит закрепить после измерения, чтобы образ запускался без аргументов.
3. В `launch/description.launch.py` (`DeclareLaunchArgument('lidar_xyz', ...)`).
   Значения по умолчанию в launch важнее, чем в xacro, поэтому меняйте в обоих местах или только в launch.

### Проверка положения

1. RViz2, Fixed Frame = `trunk`. Добавьте RobotModel, TF и LaserScan (`/scan`).
2. **Направление лидара.** Поставьте коробку строго перед собакой в ~1 м. Точки скана должны
   появиться на +X. Если они сбоку или сзади, исправьте yaw в `lidar_rpy` (±1.5708 или 3.1416).
   Если коробка справа отображается слева, скан зеркалится: переключите `laser_scan_dir`.
3. **Высота и сдвиг лидара.** Прямая стена, параллельная корпусу: в RViz скан должен лечь
   на неё ровно при повороте собаки на месте. Если стена «ездит», подправьте x/y.
4. **Камера.** Добавьте PointCloud2 (`/camera/camera/depth/color/points`, временно
   `realsense_pointcloud:=true`). Облако пола должно лечь на z ≈ −высота стойки относительно trunk, а стена —
   совпасть со сканом лидара. Пол «уходит» вверх или вниз — подправьте pitch в `d435_rpy`.
5. **Собственное тело в скане.** Если голова или камера закрывают сектор, в скане появятся точки на
   расстоянии <0.3 м. Вырежьте сектор: `lidar_crop:=true lidar_crop_min:=… lidar_crop_max:=…`
   (градусы от метки 0° лидара).
