# Контракты

Машиночитаемый источник имён — `config/topics.json`. Это **выбранные командой**
имена; ТЗ явно фиксирует только `/cmd_vel`, `/tf`, `/tf_static`.
Адаптеры организаторов приводят свои native topics к этому контракту.
Имена не утверждаются как уже существующие в предоставленном SDK.

| Интерфейс | Тип | Издатель → потребитель |
| --- | --- | --- |
| `/control/manual_cmd_vel` | `geometry_msgs/msg/Twist` | teleop → command_gate |
| `/control/nav_cmd_vel` | `geometry_msgs/msg/Twist` | конечный выход Nav2 → command_gate |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | command_gate → stock driver или custom policy |
| `/control/joint_command` | `go1_interfaces/msg/JointCommand` | policy → low driver |
| `/joint_states` | `sensor_msgs/msg/JointState` | driver → estimator/policy/TF |
| `/imu/data` | `sensor_msgs/msg/Imu` | driver → estimator/policy |
| `/odom` | `nav_msgs/msg/Odometry` | estimator → Nav2 / RViz / bag |
| `/scan` | `sensor_msgs/msg/LaserScan` | lidar adapter → SLAM / Nav2 |
| `/camera/{left,right,front}/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | camera → detector / RViz / bag |
| `/perception/aruco/detections` | `go1_interfaces/msg/MarkerDetections` | detector → collector / mission / bag |
| `/perception/aruco/unique_ids` | `go1_interfaces/msg/MarkerDetections` | collector → RViz/debug / bag |
| `/mission/final_goal` | `geometry_msgs/msg/PoseStamped` | RViz → mission |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | mission → Nav2 action server |

Единицы SI, координаты REP-103: x вперёд, y влево, z вверх, углы в радианах.
Сопоставление IMU, joint order и signs с FreeDog обязательно проверяется физически.
`JointCommand` содержит 12 имён и 12 значений q,dq,kp,kd,tau; порядок определяет паспорт
модели. Драйвер отклоняет несовпадающие имена, нечисловые/устаревшие сообщения и передаёт
каждую принятую команду через обязательные механизмы безопасности форка SDK.
Точные предельные координаты берутся из этого форка, не задаются по памяти.

`MarkerDetections.header` — stamp исходного кадра и optical frame; `camera` —
`left`, `right` или `front`. `ids` — ID в кадре, без заранее известного списка меток.
Накопитель подтверждает ID несколькими кадрами одной камеры (настраиваемое решение,
не требование ТЗ), повтор stamp не считается новым кадром. Итоговый JSON содержит
только данные текущего процесса/попытки, создаётся в новом каталоге и не перезаписывает
старую попытку. Перезапуск во время зачёта запрещён; нельзя сбрасывать результаты в ходе заезда.

## TF и одометрия

`map → odom → base_link → {lidar_link, imu_link, camera_*_optical_frame}`.
Динамические TF получают реальные timestamp; синхронизация часов Jetson/ПК обязательна.
Экструзики, camera_info, footprint, высоты и ориентации измеряются на роботе. Пустая
калибровка блокирует готовность; фиктивного static TF и одометрии из cmd_vel нет.
`odom → base_link` публикует только выбранный estimator, `map → odom` — SLAM при
картографировании или AMCL при навигации по сохранённой карте.

## QoS

- Скорости: reliable, volatile, depth=1, без transient durability. Driver имеет
  собственный timeout, ограничение очереди и проверку возраста команд.
- Камеры, lidar, IMU: sensor data / best effort, volatile, небольшие очереди.
- Обнаружения: reliable/volatile; уникальные ID: reliable/transient_local/depth=1.
- `/tf_static`, `/map`, полные costmap: transient_local для late join recorder.
- `/tf`: volatile. Схема bag overrides — `config/bag_qos.yaml`.

Реальный offered QoS проверяется `ros2 topic info -v`. Команды и критические датчики
проверяются под нагрузкой при записывающем recorder.

Nav2 в разных версиях может использовать TwistStamped. На границе команд требуется
ровно Twist по ТЗ: настроить поддерживаемый параметр `enable_stamped_cmd_vel: false`
либо явный адаптер. При velocity_smoother / collision_monitor remap делают на конечном
выходе цепочки, чтобы не обойти их обработку.


## Камеры и временные метки

Camera producer реализуется на C++ с UnitreeCameraSDK и OpenCV 4.1.1, без cv_bridge.
Сетевой контракт CompressedImage сохраняется, поэтому ABI головы и камер независимы.
Источник времени — capture timestamp, приведённый к синхронизированным часам хоста.
Chrony работает на всех хостах; адрес/проверки — `docs/network_and_time.md`.
Нельзя заменять capture stamp временем получения кадра на голове без явной оценки задержки.


## Граница актуального FreeDog

Low-level: `JointCommand` → явный mapping в `JointTargets` FR/FL/RR/RL hip/thigh/calf →
`LowLevelSession.send_targets(command_at=...)` → `Go1Client.send_safe()`.
Kp/Kd передаются SDK с правильным регистром; native Unitree Safety и подключённый
collision.check_path выполняются перед обычной активной отправкой. Геометрия checker
не реализована; отсутствие checker запрещает активную сессию.

Header.stamp не является SDK command_at: перед вызовом переводится проверенный
возраст команды в локальный monotonic domain с учётом очереди и inference. Пакеты
SDK получаются только при свежей LowState с новым tick. Публикация Twist 50 Гц сама
по себе не задаёт частоту protected low-level control. Stock high-level путь отдельный.
