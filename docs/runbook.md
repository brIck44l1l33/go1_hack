# Сборка и запуск

## Подтверждённые базы и ограничения

Использовать [таблицу организаторов](organizer/images.md):

| Модуль | База | ОС внутри контейнера | Архитектура |
| --- | --- | --- | --- |
| Голова | `registry.cookcloud.ru/base_images/ros2-base-humble-jetson:v1.0.1` | Ubuntu 18.04, Humble из исходников | arm64 |
| Левая и правая камеры | `registry.cookcloud.ru/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0` | Jetson edition + OpenCV 4.1.1 + SDK | arm64 |
| ПК, при контейнерной разработке | `registry.cookcloud.ru/base_images/ros2-base-humble-amd64:v1.0.1` | Ubuntu 22.04 + Humble | amd64 |

Основной Registry команды для pull/push — **`registry.cookcloud.ru`**.
Адреса баз в таблице, Dockerfile и `.env.example` уже используют этот hostname.
Generic arm64 Ubuntu 22.04 не подставлять вместо Jetson edition.
Исходник Jetson Dockerfile основан на L4T r32.7.1 / JetPack 4.6.x; фактический
JetPack на платах и digest скачанных образов всё равно нужно проверить.

В исходниках баз ROS setup находится в `/opt/ros/humble/install/setup.bash`.
Наши Dockerfile параметризуют путь через `ROS_SETUP_FILE` и подключают
`/opt/cyclonedds_ws/install/setup.bash`, если база использует отдельный DDS overlay.
Entrypoint организаторов `/ros2_custom_entrypoint.sh` сохранён: сначала его UID/GID,
затем ROS и overlay решения. Это важно для доступа пользователя к устройствам и данным.
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` выбран для согласованного DDS окружения.

В camera image OpenCV/CMake фиксируются по `/opt/opencv-4.1.1/lib/cmake/opencv4`.
Сборка требует ровно 4.1.1, не полагается на системный pkg-config и не ставит cv_bridge.
Не выполнять глобальное обновление OpenCV/ROS через apt или pip в camera image.
Для source-built Humble дополнительные ROS-пакеты собирать в совместимом overlay;
Jammy deb-пакеты не смешивать с Bionic/Jetson базой.

## Подготовка на каждом Jetson

Согласовать окно испытаний с другой командой. Использовать выданную пользовательскую
учётную запись; пароли в Git и Dockerfile не добавлять. Реальные адреса и роли плат —
[сеть и время](network_and_time.md). На каждом хосте до ROS настроить Chrony.
Проверить установленный NVIDIA container runtime через `docker info`.

```bash
cp deploy/.env.example deploy/.env
# Заполнить DOMAIN_ID и командные имена образов; HOST_UID/HOST_GID взять из id.
id -u
id -g
set -a
source deploy/.env
set +a

docker login "$REGISTRY"
docker pull "$HEAD_BASE_IMAGE"
docker pull "$CAMERA_BASE_IMAGE"
```

`docker login` выполняется с выданной учётной записью, если Registry требует
авторизацию. Для чтения публичных баз она может не требоваться; push своих образов
требует прав на namespace команды. Пароли и токены не записывать в `.env` или Git.
Если `.env` уже создан, обновить в нём `REGISTRY`, `HEAD_BASE_IMAGE`, `CAMERA_BASE_IMAGE`
и registry-префикс собственных образов. DOMAIN_ID, UID/GID и другие параметры хоста сохранить.
В `.env.example` имена своих образов оставлены UNSET: namespace и тег выбираются командой.

Сборку выполнять на целевом Jetson / совместимом ARM64 builder:

```bash
docker build -f docker/Dockerfile.head --build-arg BASE_IMAGE="$HEAD_BASE_IMAGE" \
  --build-arg ROS_DISTRO="$ROS_DISTRO" --build-arg ROS_SETUP_FILE="$HEAD_ROS_SETUP_FILE" \
  -t "$HEAD_IMAGE" .
docker build -f docker/Dockerfile.camera --build-arg BASE_IMAGE="$CAMERA_BASE_IMAGE" \
  --build-arg ROS_DISTRO="$ROS_DISTRO" --build-arg ROS_SETUP_FILE="$CAMERA_ROS_SETUP_FILE" \
  -t "$CAMERA_IMAGE" .
```

После успешной проверки сборок публиковать свои образы (это команды инструкции,
публикация из этого workspace не выполнялась):

```bash
docker push "$HEAD_IMAGE"
docker push "$CAMERA_IMAGE"
```

`HEAD_IMAGE` и `CAMERA_IMAGE` должны начинаться с `registry.cookcloud.ru/` и содержать
разрешённый namespace команды. Встроенный namespace `base_images` и namespace
организаторских camera-баз не использовать для публикации своего решения.
Для релиза записать фактические digests из Registry и проверять pull по полному имени
`registry.cookcloud.ru/<TEAM_NAMESPACE>/<IMAGE>@sha256:<DIGEST>`.

Camera build собирает только `go1_cameras`, без head-пакетов и генерации custom msg.
В head собирается весь каркас, но vendor-camera OpenCV проверяется только в camera image.
Новые Python executables должны использовать Python, с которым собран rclpy в базе;
скрипты tools запускаются на рабочем ПК. SDK/runtime не обновлять вслепую через pip.

Head Dockerfile устанавливает актуальный FreeDog fork из `config/freedog_sdk.lock.json`
через `docker/install_freedog_sdk.py` и собирает native robot_interface из pinned
официального SDK. Исходники и native binding кешируются отдельно от приложения.

**До этой сборки база должна предоставлять CPython 3.10 и совместимый rclpy.**
Стандартная Jetson edition Bionic не считается автоматически подходящей: installer
прерывается при неверном Python/ABI. Подготовить совместимую производную базу при
необходимости; не заменять её generic Jammy и не ставить Jammy-wheel наугад.
Метод сборки, API и геометрический collision hook — [freedog_sdk.md](freedog_sdk.md).
Проверка offline импорта не равна аппаратной проверке на Nano.

Фактический commit SDK камеры извлечь из `/opt/UnitreecameraSDK` в скачанной базе.
Пути проверены по исходникам баз, но Registry-образы здесь не скачивались.

## Три Jetson

Файл `.env` на всех хостах имеет один назначенный DOMAIN_ID, но HOST_UID/HOST_GID
соответствуют локальному выделенному пользователю. Compose использует `network_mode:
host` и `runtime: nvidia`. Устройства SDK/лидара/USB и необходимые группы добавляются
после проверки на роботе. Host network и NVIDIA runtime сами по себе не открывают
все нужные device nodes. Для штатных камер нужен SDK, не V4L2 capture.

На голове, dev без движения:

```bash
docker compose --env-file deploy/.env -f deploy/compose.yaml --profile head up head
```

На плате, подтверждённой как левая камера:

```bash
CAMERA_SIDE=left docker compose --env-file deploy/.env -f deploy/compose.yaml \
  --profile camera up camera
```

На плате, подтверждённой как правая камера:

```bash
CAMERA_SIDE=right docker compose --env-file deploy/.env -f deploy/compose.yaml \
  --profile camera up camera
```

В upstream Compose камеры используются `ipc: host`, `privileged: true` и `/dev:/dev`.
Этот вариант вынесен в `deploy/compose.camera-hardware.yaml`, отдельно от dev-профиля.
После реализации adapter и согласования окна оборудования запускать на camera host:

```bash
CAMERA_SIDE=left docker compose --env-file deploy/.env -f deploy/compose.yaml \
  -f deploy/compose.camera-hardware.yaml --profile camera up camera
```

Профиль предоставляет контейнеру все устройства хоста; узкую конфигурацию devices/groups
можно выбрать после проверки требований SDK на роботе. Параметр `right` — на второй плате.

Не подставлять .14/.15 в left/right по предположению. Camera launch пока блокируется:
есть C++-контракт и проверка среды, нет SDK adapter/publisher.
`gait.launch.py`, `mapping.launch.py`, `navigation.launch.py` также блокированы до
реализации FreeDog, watchdog и аппаратной интеграции. Конфигурация образа не снимает блокировку.

## Внешний ПК

Использовать Humble и сгенерированный `go1_interfaces` для bag replay. Отдельный
контейнер ПК в Compose не добавлен; рекомендованный amd64-образ доступен как среда
разработки, при его использовании отдельно настроить RViz/доступ к дисплею.

```bash
# В .env должны быть назначенные значения DOMAIN_ID.
set -a
source deploy/.env
set +a
export ROS_LOCALHOST_ONLY=0
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/check_time_sync.py
rviz2
```

Для mapping teleop remap: `/cmd_vel` → `/control/manual_cmd_vel`.
Для navigation RViz Goal Tool Topic: `/mission/final_goal`, Fixed Frame: `map`.
Инициализация AMCL — до движения. Не отправлять goals прямо в Nav2: финальная поза
проходит однократный latch исполнителя миссии.

Displays: `/map`, TF/RobotModel, `/odom`, AMCL particle cloud (тип по версии), `/scan`,
обе costmap, `/plan`, три compressed-видеопотока и уникальные ID. Сохранить RViz config
после стендовой настройки; вымышленные модель и калибровки не используются.

Перед аппаратными испытаниями: `python3 tools/check_repo.py --hardware`. Это проверка
заполненности и заявленных флагов интеграции, не разрешение на движение и не замена стенду.
