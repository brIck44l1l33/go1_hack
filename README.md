# Go1 — очный хакатон

Монорепозиторий команды: исходники ROS 2, контейнеры трёх Jetson Nano,
запуск на внешнем ПК, проверка интерфейсов и материалы для сдачи.
Основание — [ТЗ очного этапа](docs/requirements/onsite_spec.docx) и
[новая документация организаторов](docs/organizer/README.md).

**Стадия: архитектура и начальный каркас.** Это не готовое решение для движения
физического робота. Полный ROS-драйвер FreeDog, драйвер камер, RL, одометрия, детектор ArUco,
Nav2 и исполнитель миссии ещё требуют реализации и испытаний.
Работают программный шлюз скоростей, накопитель ID, low-level адаптер актуального
SDK и инструменты подготовки записи. Это ещё не аппаратная приёмка.
Запуски с оборудованием намеренно завершаются ошибкой до подключения SDK.

## Схема контейнеров

Целевая схема развёртывания: **два образа, три контейнера на трёх Jetson**.
Голова наследует `ros2-base-humble-jetson:v1.0.1`, камеры —
`extra-humble-jetson-camera:v1.0.0` из `registry.cookcloud.ru`.
Обе базы относятся к Jetson edition: **Ubuntu 18.04 + ROS 2 Humble**, ARM64.
Обычный `ros2-base-humble-arm64` использует Ubuntu 22.04 и является другой базой.
Состав головного контейнера показан для полной интеграции; сейчас его профиль
`dev` запускает только шлюз скоростей с отключённым источником команд.

```mermaid
flowchart TB
    subgraph PC["Внешний ПК — ROS 2 на хосте"]
        rviz["RViz2 и teleop — Humble, Ubuntu 22.04"]
        recorder["rosbag2: запись попытки"]
    end

    subgraph HEAD_HOST["Головной Jetson Nano"]
        head["head — Jetson Humble, Python SDK + C++/ROS"]
    end

    subgraph LEFT_HOST["Корпусный Jetson Nano №1"]
        left["camera — C++, SDK + OpenCV 4.1.1, side=left"]
    end

    subgraph RIGHT_HOST["Корпусный Jetson Nano №2"]
        right["camera — C++, SDK + OpenCV 4.1.1, side=right"]
    end

    rviz -->|"Цель или teleop по профилю"| head
    head -->|"Карта, TF, маршрут и видео"| rviz
    left -->|"Сжатое видео left"| head
    right -->|"Сжатое видео right"| head
    left -->|"Сжатое видео left"| rviz
    right -->|"Сжатое видео right"| rviz
    head <-->|"FreeDog SDK с обязательной защитой"| robot["Unitree Go1"]
    head -->|"Команды, TF, odom, карта, lidar, costmaps, front video, ArUco"| recorder
    left -->|"Сжатое видео left"| recorder
    right -->|"Сжатое видео right"| recorder
```

| Где | Образ / сервис Compose | Состав после интеграции |
| --- | --- | --- |
| Головной Jetson | `HEAD_IMAGE` / `head` | Драйвер FreeDog, управление походкой, одометрия и TF, SLAM/локализация, Nav2, миссия, ArUco, подключение лидара и RealSense D435 |
| Корпусный Jetson №1 | `CAMERA_IMAGE` / `camera`, `CAMERA_SIDE=left` | Драйвер левой камеры через официальный SDK, публикация сжатого потока |
| Корпусный Jetson №2 | `CAMERA_IMAGE` / `camera`, `CAMERA_SIDE=right` | Драйвер правой камеры через официальный SDK, публикация сжатого потока |
| Внешний ПК | Без отдельного контейнера в текущем Compose | RViz2, teleop для разрешённых профилей, запись bag |

Стрелки ROS 2 показывают потоки данных между узлами в общей сети робота.
Оба сервиса используют `network_mode: host`; все контейнеры, RViz2 и recorder
работают с одним назначенным команде `ROS_DOMAIN_ID`. Доступ к устройствам и SDK
настраивается отдельно. Образы запускаются с NVIDIA runtime, а entrypoint
организаторов сохраняет настройку пользователя по `HOST_UID`/`HOST_GID`.
NTP/Chrony настраивается на хостах трёх Jetson и внешнего ПК до старта ROS 2;
параметры — в [инструкции сети и времени](docs/network_and_time.md).
Соединением управления с Go1 владеет только `go1_driver`
в головном контейнере; боковые контейнеры обслуживают только свои камеры.
В навигационном зачёте участник задаёт одну конечную цель до движения;
после старта допускаются наблюдение и аварийная остановка.

## Быстрый старт без робота

На рабочем ПК — Python 3.10+; для проверок достаточно стандартной библиотеки:

```bash
make check
make test
python3 tools/record_attempt.py --attempt practice-01
```

Последняя команда только печатает команду записи. Для ROS 2 в установленном
окружении организаторов:

```bash
# Рабочий ПК Ubuntu 22.04 с пакетной установкой Humble:
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch go1_bringup dev.launch.py
```

В Jetson edition setup находится в `/opt/ros/humble/install/setup.bash`;
контейнеры подключают его и DDS overlay автоматически через свои entrypoint.

`dev` запускает шлюз с `source=disabled`: `/cmd_vel` содержит только нули.
Накопитель меток запускается отдельно для каждой попытки с новым каталогом:

```bash
ros2 run go1_perception marker_collector --ros-args   -p attempt_id:=practice-01 -p output_dir:=/data/attempts/practice-01/markers
```

## Компоненты и распределение

| Пакет/каталог | Назначение | Место запуска |
| --- | --- | --- |
| `go1_interfaces` | Контракт обнаружений ArUco и команд суставов | Все Jetson и ПК с bag/RViz |
| `go1_driver` | Единственный владелец SDK, штатный/низкоуровневый режим, защита SDK | Голова |
| `go1_control` | Выбор источника скорости, watchdog; адаптация собственной походки | Голова |
| `go1_cameras` | C++-адаптер SDK, OpenCV 4.1.1 без cv_bridge, параметры left/right | Два корпусных Jetson |
| `go1_perception` | Детектор ArUco (план), накопитель уникальных ID | Голова |
| `go1_navigation` | SLAM, локализация, Nav2 и конфигурация полигона | Голова |
| `go1_mission` | Одна внешняя цель, обследование стен, промежуточные цели | Голова |
| `go1_description` | TF, реальные размеры, калибровки и footprint | Голова |
| `go1_bringup` | Профили запуска и общие параметры | Голова / ПК |
| `docker/`, `deploy/` | Два образа: head и универсальный side-camera | Три Jetson |
| `tools/`, `tests/` | Проверки, запись попыток, фиксация исходников | Разработка / ПК |
| `evidence/`, `models/` | Доказательства обучения и паспорт экспортированной политики | Репозиторий / внешнее хранилище |

## Документы команды

- [Архитектура и потоки команд](docs/architecture.md).
- [Точные интерфейсы, TF и QoS](docs/interfaces.md), [реестр топиков](config/topics.json).
- [Требования ТЗ и состояние выполнения](docs/requirements/traceability.md).
- [Порядок разработки и распределение задач](CONTRIBUTING.md), [первый backlog](docs/backlog.md).
- [Сборка, три Jetson и внешний ПК](docs/runbook.md).
- [Попытка, bag, RViz и сдача](docs/acceptance.md).
- [Сеть, адреса плат и NTP на хостах](docs/network_and_time.md).
- [Актуальный FreeDog: API, native binding и совместимость Jetson](docs/freedog_sdk.md).
- [Подтверждённые и ещё неизвестные параметры](config/integration.json), [сетевая конфигурация](config/network.json).
- [Индекс документации организаторов](docs/organizer/README.md).

## Образы и запуск

| Назначение | Базовый образ в registry.cookcloud.ru |
| --- | --- |
| Головной Jetson | `registry.cookcloud.ru/base_images/ros2-base-humble-jetson:v1.0.1` |
| Обе боковые камеры | `registry.cookcloud.ru/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0` |
| Рабочий ПК amd64, если нужен контейнер | `registry.cookcloud.ru/base_images/ros2-base-humble-amd64:v1.0.1` |

Для pull/push образов команда использует **`registry.cookcloud.ru`**.
Свои образы публикуются в namespace команды с выданными правами; пример имён —
в `deploy/.env.example`. Отдельные сервисы:
Nextcloud — `cloud.lab.home.arpa`, NTP — `ntp.lab.home.arpa` (`192.168.88.50`).

Скопируйте `deploy/.env.example` в `deploy/.env`: базы и Humble уже заполнены,
нужно назначить командные `HEAD_IMAGE`/`CAMERA_IMAGE`, выданный DOMAIN_ID и UID/GID.
Для уже созданного `.env` обновите `REGISTRY`, адреса баз и своих образов, сохранив
назначенные DOMAIN_ID и UID/GID. Сборка, pull/push и запуск каждой платы — в [runbook](docs/runbook.md).
Для двух камер используется один образ с `CAMERA_SIDE=left/right`.

Штатные камеры требуют UnitreeCameraSDK и OpenCV **4.1.1** в отдельном процессе
без `cv_bridge`; head-perception может использовать свой OpenCV. Предпочтительный
язык аппаратных узлов — C++, FreeDog Python допустим. Для RL рекомендован GPU,
но ONNX/TensorRT/CUDA backend выбирается после проверки реального JetPack и модели.

Актуальный FreeDog — [Urika000/free-dog-unitree-safety](https://github.com/Urika000/free-dog-unitree-safety),
закреплён commit `b91bb9d87c0e7d1e00c0c14c43b301fe324ca619`. Low-level команды проходят `send_safe()` с
PositionLimit/PowerProtect и подключаемым collision checker. Активный адаптер требует
реальный checker; его геометрия и аппаратная проверка ещё не готовы.

**Новый SDK требует Python 3.10+ и native robot_interface.** Head Dockerfile собирает
его из исходников и требует CPython 3.10 с совпадающим rclpy ABI. Совместимость с
выбранной Jetson/Bionic базой ещё не подтверждена: при несовпадении Python build
остановится, пока не подготовлена совместимая база. Готовые Jammy wheel автоматически
не устанавливаются. Camera image сохраняет SDK/OpenCV 4.1.1.

Адрес головы, соответствие `.14`/`.15` камерам, словарь ArUco и калибровки ещё не подтверждены.
Версии образов фиксируются по digest. CI на amd64/Humble проверяет каркас;
он не подтверждает ABI камер и совместимость с Jetson/L4T.

## Первое размещение на GitHub

Локальный Git уже инициализирован; удалённый репозиторий не назначен.
Если используется ZIP, история сохранена в `go1-team.bundle` рядом с каталогом:

```bash
git clone go1-team.bundle go1-team-work
cd go1-team-work
git remote remove origin
git remote add origin <URL_РЕПОЗИТОРИЯ_КОМАНДЫ>
git push -u origin main
# Если bundle открыт на рабочей ветке, отправить её отдельно и создать PR в main:
git push -u origin HEAD
```

Публикация контейнеров и выдача доступа организаторам выполняются командой перед сдачей.

## Фронтальная камера RealSense

[Сборка, настройка, запуск и результаты тестирования RealSense D435](docs/realsense.md).

## ArUco

- [Детектор ArUco](src/go1_aruco_detector/README.md)
- [Результаты интеграционных испытаний](docs/aruco-validation.md)
