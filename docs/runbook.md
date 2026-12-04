# Сборка и запуск

## Неизвестные зависимости

`config/integration.json` содержит только подтверждённое и поля UNSET. Нужны:
базовые head/camera образы, ROS_DISTRO, ссылки и commit FreeDog/camera SDK,
их способы установки, SDK API, параметры сети/оборудования, словарь ArUco и калибровки.
В ТЗ не указаны доступность Python bindings и lidar model. При C++ SDK без bindings
реализовать backend в C++ в соответствующем пакете; ROS-контракты сохраняются.
Не использовать V4L2 вместо официального SDK штатных камер без подтверждения API.

Dockerfile требует подготовленного базового образа с ROS 2, Python, colcon и
зависимостями package.xml. Он не предполагает, что образ организаторов уже имеет
эти инструменты: preflight сборки выдаёт ошибку, при необходимости расширить базу.
SDK пока не устанавливаются: после получения добавить закреплённый commit и проверку
в Dockerfile. Папка `third_party/` содержит правила, но не случайные копии чужого кода.

```bash
cp deploy/.env.example deploy/.env
# Заполнить локальный .env реальными значениями, не коммитить.
set -a
source deploy/.env
set +a
# На целевом ARM64 / совместимом builder:
docker build -f docker/Dockerfile.head --build-arg BASE_IMAGE="$HEAD_BASE_IMAGE"   --build-arg ROS_DISTRO="$ROS_DISTRO" -t "$HEAD_IMAGE" .
docker build -f docker/Dockerfile.camera --build-arg BASE_IMAGE="$CAMERA_BASE_IMAGE"   --build-arg ROS_DISTRO="$ROS_DISTRO" -t "$CAMERA_IMAGE" .
```

Не считать x86 CI подтверждением работы на Nano. Нативные зависимости ONNX, TensorRT,
CUDA и SDK проверять именно в базах организаторов. Крупные модели скачивать по
проверяемому SHA256 из паспорта; имя файла не подтверждает совместимость.

## Три Jetson

Скопировать заполненный `.env` на каждый хост; для камер менять только CAMERA_SIDE.
Конфигурация Compose использует host network и один назначенный DOMAIN_ID.
Доступ к устройствам намеренно не задан как privileged: добавить конкретные устройства,
сокеты и разрешения после проверки SDK. Host network не предоставляет доступ к USB.

Голова, программный dev без движения:

```bash
docker compose --env-file deploy/.env -f deploy/compose.yaml --profile head up head
```

Корпусный Jetson №1, левая камера:

```bash
CAMERA_SIDE=left docker compose --env-file deploy/.env -f deploy/compose.yaml   --profile camera up camera
```

Корпусный Jetson №2, правая камера:

```bash
CAMERA_SIDE=right docker compose --env-file deploy/.env -f deploy/compose.yaml   --profile camera up camera
```

Camera launch пока выдаёт явную ошибку об отсутствующем backend. Для головы доступны
точки запуска `gait.launch.py`, `mapping.launch.py`, `navigation.launch.py`; сейчас
они блокируются до аппаратной интеграции. Не выдавать dev за готовое решение.

Реализовать head launch после SDK: драйвер + выбранный policy/stock pipeline,
сенсоры и TF; mapping добавляет SLAM, navigation — AMCL+Nav2+mission+detector.
Переключать профиль только до попытки и только после безопасной остановки драйвера.

## Внешний ПК

Использовать то же ROS 2 окружение и сгенерированный `go1_interfaces` для bag replay:

```bash
export TEAM_ROS_DOMAIN_ID=<ЗНАЧЕНИЕ_ОРГАНИЗАТОРОВ>
export ROS_DOMAIN_ID="$TEAM_ROS_DOMAIN_ID"
export ROS_LOCALHOST_ONLY=0
source install/setup.bash
rviz2
```

Для mapping teleop remap: `/cmd_vel` → `/control/manual_cmd_vel`.
Для navigation RViz Goal Tool Topic: `/mission/final_goal`, Fixed Frame: `map`.
Инициализацию позы AMCL закончить до движения. Не отправлять RViz goals прямо в Nav2:
финальная поза должна пройти однократный latch исполнителя миссии.

RViz displays после настройки: Map `/map`, RobotModel/TF, Odometry `/odom`,
облако частиц `/particle_cloud` (тип/display выбрать по версии AMCL), LaserScan `/scan`,
глобальная/локальная costmap, Path `/plan`, три изображения compressed через
image_transport, текст/панель уникальных ID. Файл RViz сохраняется после стендовой настройки;
каркас не подставляет вымышленные модель и калибровки.

Перед физическим запуском: `python3 tools/check_repo.py --hardware`.
Он проверяет заполненность данных, но **не разрешает движение** и не заменяет стенд.
Организационные ограничения: согласованное окно робота, один процесс SDK и общий domain.
