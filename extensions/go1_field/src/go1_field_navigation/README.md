> **Задание 2 на RL-походке — см. TASK2.md в корне репозитория go1_hack.** Ниже — исходное описание коллег (штатная походка).

# Картография и навигация Go1 из отдельного контейнера

В каталоге extensions/go1_field находятся отдельный Dockerfile, ROS workspace и команда field. Исходный проект собирается прежними командами. COLCON_IGNORE отделяет расширение при сборке из корня; Docker копирует внутрь только src расширения. В образе нет go1_control, ONNX или RL-политики. Пакеты D500, адаптера и RF2O взяты из приложенных архивов. Nav2 использует SmacPlanner2D, DWB и AMCL. Карта хранится на хосте и доступна обоим режимам.

## Создание на Jetson (Linux Docker Engine)

Из корня распакованного go1_hack-main:

    cd extensions/go1_field
    docker build --platform linux/arm64 -t go1-field:humble .
    mkdir -p "$HOME/go1-field-maps"
    ls -l /dev/serial/by-id/

Задайте выделенный свободный ROS_DOMAIN_ID для этой пары контейнер/ноутбук. Пример 73 подходит только если его не используют основная система и другие команды. Направьте D500 в один драйвер; если порт занят другим процессом, согласуйте освобождение или доставку внешнего /scan в выделенный домен. Два драйвера физического UART одновременно работать не могут. Укажите актуальный ttyUSB вместо примера, если он изменился:

    export FIELD_DOMAIN=73
    export FIELD_TTY=/dev/ttyUSB0
    docker run -d --init --name go1-field --network host \
      -e ROS_DOMAIN_ID="$FIELD_DOMAIN" \
      --device "$FIELD_TTY:$FIELD_TTY:r" \
      -v "$HOME/go1-field-maps:/maps" \
      go1-field:humble

Устройство должно быть видно по тому же имени, что и /sys/class/tty. После переподключения с другим номером пересоздайте только go1-field с новым устройством. Для использования только внешнего /scan исключите --device и передайте use_lidar:=false. Встроенный драйвер ищет поддерживаемый USB ID и проверяет входящие пакеты. На ноутбуке при необходимости собрать образ через buildx --platform linux/arm64 --load, затем docker save/load. Не используйте Jammy apt на хосте Nano: все зависимости ставятся в отдельном образе на основе организаторского ros2-base-humble-arm64:v1.0.1 из Dockerfile.go1_control проекта. Сборка требует доступ к реестру, apt и релизу SDK; доступность этих источников на вашем Jetson проверяется при сборке.

## Режим 1. Снятие и сохранение карты

    docker exec -it go1-field field mapping use_lidar:=true

Запускаются go1_lidar, scan_adapter, RF2O и slam_toolbox. Цепочка TF по умолчанию map → odom_lidar → mapping_base → base_laser. mapping_base совпадает с лидаром; здесь не требуется URDF. В другом терминале:

    docker exec go1-field field ros2 topic hz /mapping/scan
    docker exec go1-field field ros2 topic info /map -v
    docker exec go1-field field save --output /maps/polygon_01

Первую команду завершайте Ctrl+C. Сохраните на стоящем роботе, пока SLAM работает. Проверьте на хосте:

    ls -lh "$HOME/go1-field-maps/polygon_01"

Должны появиться map.yaml, map.pgm, map.json. Перед навигацией завершите именно launch картографии через Ctrl+C. Штатный драйвер движения для снятия карты не запускается.

## Режим 2. Навигация по сохранённой карте

Нужен проверенный TF base_link → base_laser в выделенном домене. Если ваш robot_state_publisher уже предоставляет его, команда такая:

    docker exec -it go1-field field navigation map:=/maps/polygon_01/map.yaml use_lidar:=true

Если TF извне не публикуется, передайте шесть **измеренных** чисел через один аргумент laser_mount:=x,y,z,roll,pitch,yaw (метры, радианы, положение base_laser относительно base_link). Установленное по умолчанию пустое значение ожидает внешний TF. Пример с вводом:

    read -rp 'x,y,z,roll,pitch,yaw: ' FIELD_MOUNT
    docker exec -it go1-field field navigation map:=/maps/polygon_01/map.yaml use_lidar:=true "laser_mount:=$FIELD_MOUNT"

Драйвер лидара → /scan → scan_adapter → /mapping/scan. RF2O по сканам создаёт /odom и odom → base_link. AMCL получает сканы и готовую карту и публикует map → odom. Эта версия работает с данными присланного D500-пакета, ей не нужны /imu/data или /joint_states. Лидар должен быть установлен горизонтально: RF2O предполагает движение в плоскости. При наличии проверенной внешней одометрии передайте odometry:=false и обеспечьте /odom и odom → base_link. Имена scan_topic и laser_frame настраиваются. При переиспользовании существующего /scan задайте фактический frame из header. Габарит costmap в src/go1_field_navigation/config/navigation.yaml предварительный (0.80 × 0.44 м). Сверьте обе costmap с реальной шириной лап и надстройкой, затем пересоберите образ. Динамической маски ног в присланном картографировании нет.

Для RViz на ноутбуке нужен Humble с rviz2 и nav2_rviz_plugins, сетевой доступ к DDS и **тот же выделенный домен**. Скопируйте папку расширения на ноутбук и из неё выполните:

    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=73  # как FIELD_DOMAIN на Jetson
    export ROS_LOCALHOST_ONLY=0
    rviz2 -d src/go1_field_navigation/rviz/navigation.rviz

Для GUI внутри контейнера передайте rviz:=true при запуске навигации и настройте доступ Docker к своему дисплею. На headless Jetson проще пользоваться RViz на ноутбуке. В RViz: 2D Pose Estimate — укажите реальное положение и курс; проверьте совмещение скана со стенами. Nav2 Goal — задайте цель со стрелкой направления. RViz отображает карту, положение по /odom и TF, контур робота и /plan. Трёхмерная модель в присланном main отсутствует. Без запуска stock можно проверить план и скорости без отправки пакетов движения.

    docker exec go1-field field ros2 action info /navigate_to_pose
    docker exec go1-field field ros2 topic echo /cmd_vel --once

## Штатная походка, только при отдельном испытании

Не запускайте при активном RL/low-level управлении реальными приводами. ROS-домены разделяют сообщения, а у физических приводов один владелец. Скрипты не запускают, не завершают и не перенастраивают исходный контейнер. После developer mode должен быть доступен Legged_sport. Версия и процедура восстановления этого сервиса на вашей прошивке не проверены. Перед включением отмените пробную цель.

    docker exec -it go1-field field stock local_ip:=192.168.123.250

В другом терминале команда реального перехода в стойку, затем штатную ходьбу с нулевой скоростью:

    docker exec go1-field field ros2 service call /go1/walk std_srvs/srv/SetBool '{data: true}'

Дождитесь walk в логе, затем задайте новую цель. Stock bridge использует API ucl.highCmd из FreeDog, UDP 192.168.123.161:8082, вход /cmd_vel (geometry_msgs/Twist, ТЗ п. 4.1; аргумент cmd_vel_topic) и внутренний /go1_field/stock_velocity. Nav2 пишет в /cmd_vel; для штатной походки запускайте навигацию с gait:=stock. Не запускайте stock вместе с go1_control (RL): у приводов один владелец. Для ненулевой скорости требуются свежие Twist, скан, одометрия и ответные кадры контроллера. Для остановки отмените цель и выполните:

    docker exec go1-field field ros2 service call /go1/walk std_srvs/srv/SetBool '{data: false}'

Подождите минимум 4 с до завершения bridge. После обрыва Ethernet или падения процесса доставка остановки не гарантируется. Проверяйте с независимой остановкой и измеряйте реальный период команд на Nano.
 
Пользуйтесь командами field mapping/navigation/stock: блокировка внутри одного go1-field исключает одновременные mapping и navigation и одновременные mapping и stock. Сохранение разрешено во время картографии. Отдельный ROS domain изолирует граф от RL, но не закрывает доступ другим программам к сети робота. Не создавайте второй экземпляр go1-field для той же машины и лидара.
