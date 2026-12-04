# Go1 — очный хакатон

Монорепозиторий команды: исходники ROS 2, контейнеры трёх Jetson Nano,
запуск на внешнем ПК, проверка интерфейсов и материалы для сдачи.
Основание — [ТЗ очного этапа](docs/requirements/onsite_spec.docx).

**Стадия: архитектура и начальный каркас.** Это не готовое решение для движения
физического робота. Адаптеры FreeDog SDK, камер, RL, одометрия, детектор ArUco,
Nav2 и исполнитель миссии ещё требуют реализации и испытаний.
Работают программный шлюз скоростей, накопитель ID и инструменты подготовки записи.
Запуски с оборудованием намеренно завершаются ошибкой до подключения SDK.

## Схема контейнеров

Целевая схема развёртывания: **два образа, три контейнера на трёх Jetson**.
Состав головного контейнера показан для полной интеграции; сейчас его профиль
`dev` запускает только шлюз скоростей с отключённым источником команд.

```mermaid
flowchart TB
    subgraph PC["Внешний ПК — ROS 2 на хосте"]
        rviz["RViz2 и teleop"]
        recorder["rosbag2: запись попытки"]
    end

    subgraph HEAD_HOST["Головной Jetson Nano"]
        head["Контейнер head — HEAD_IMAGE"]
    end

    subgraph LEFT_HOST["Корпусный Jetson Nano №1"]
        left["Контейнер camera — CAMERA_IMAGE, side=left"]
    end

    subgraph RIGHT_HOST["Корпусный Jetson Nano №2"]
        right["Контейнер camera — CAMERA_IMAGE, side=right"]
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
настраивается отдельно. Соединением управления с Go1 владеет только `go1_driver`
в головном контейнере; боковые контейнеры обслуживают только свои камеры.
В навигационном зачёте участник задаёт одну конечную цель до движения;
после старта допускаются наблюдение и аварийная остановка.

## Быстрый старт без робота

Python 3.10+; для проверок достаточно стандартной библиотеки:

```bash
make check
make test
python3 tools/record_attempt.py --attempt practice-01
```

Последняя команда только печатает команду записи. Для ROS 2 в установленном
окружении организаторов:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch go1_bringup dev.launch.py
```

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
| `go1_cameras` | Адаптер официального SDK камер, параметры left/right | Два корпусных Jetson |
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
- [Неизвестные параметры организаторов](config/integration.json).

## Образы и запуск

Конкретные Registry, базовые образы, ROS 2 и SDK в ТЗ не названы.
Заполните `deploy/.env.example` в локальный `deploy/.env` и `config/integration.json`.
В инструкции [runbook](docs/runbook.md) приведены отдельные команды для головы,
левой камеры, правой камеры и внешнего ПК. Поля `UNSET` блокируют аппаратную проверку.
На двух корпусных Jetson используется один образ `CAMERA_IMAGE` с разным `CAMERA_SIDE`.
Версии образов указываются по digest и фиксируются в `releases/<tag>.json`.

Официальное ТЗ не задаёт ROS-дистрибутив и точную версию JetPack.
Humble в CI — только переносимый профиль проверки сборки, не утверждение о совместимости
базовых образов организаторов с Ubuntu 22.04 или Jetson Nano.

## Первое размещение на GitHub

Локальный Git уже инициализирован; удалённый репозиторий не назначен.
Если используется ZIP, история сохранена в `go1-team.bundle` рядом с каталогом:

```bash
git clone go1-team.bundle go1-team-work
cd go1-team-work
git remote remove origin
git remote add origin <URL_РЕПОЗИТОРИЯ_КОМАНДЫ>
git push -u origin main
```

Публикация контейнеров и выдача доступа организаторам выполняются командой перед сдачей.
