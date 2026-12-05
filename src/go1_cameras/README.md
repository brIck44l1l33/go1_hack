# go1_cameras

## Назначение

Собственный ROS 2-драйвер боковых камер робота Unitree Go1,
реализованный на C++ с использованием официального Unitree Camera SDK.

Драйвер предназначен для запуска на двух корпусных Jetson Nano.
Оба компьютера используют одинаковый Docker-образ с различными
параметрами запуска.

## Функциональность

- Получение кадров через Unitree Camera SDK.
- Выбор оптического канала стереокамеры.
- Сжатие изображений в JPEG средствами OpenCV.
- Публикация изображений в ROS 2.
- Настройка частоты захвата и публикации.
- Настройка качества JPEG.
- Проверка соответствия стороны камеры.
- Работа с временными метками SDK.
- Синтетический режим для тестирования без робота.
- Режим публикации изображений из файла.

## Программное окружение

- Архитектура: ARM64.
- ROS 2: Humble.
- ОС контейнера: Ubuntu 18.04.
- OpenCV: строго 4.1.1 для аппаратной сборки.
- Unitree Camera SDK: /opt/UnitreecameraSDK.
- Ревизия SDK: ecd2058ba3f033af11c2d2a0306b44cc8d819332.

Базовый Docker-образ:

registry.cookcloud.ru/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0

Драйвер не использует cv_bridge.
Не следует обновлять OpenCV через apt или pip внутри образа
камер, поскольку это может нарушить бинарную совместимость SDK.

## ROS 2-интерфейсы

| Топик | Тип сообщения |
|---|---|
| /camera/left/image_raw/compressed | sensor_msgs/msg/CompressedImage |
| /camera/right/image_raw/compressed | sensor_msgs/msg/CompressedImage |

По умолчанию используется SensorDataQoS.

Распознавание ArUco выполняется отдельно, на головном Jetson Nano.

## Параметры настройки

| Переменная .env | Значение по умолчанию | Назначение |
|---|---|---|
| CAMERA_SIDE | left | Сторона робота |
| CAMERA_DEVICE_NODE | 0 | Номер устройства |
| CAMERA_EYE | left | Оптический канал |
| CAMERA_CAPTURE_FPS | 30 | Частота захвата, Гц |
| CAMERA_PUBLISH_FPS | 10.0 | Частота публикации, Гц |
| CAMERA_JPEG_QUALITY | 85 | Качество JPEG |
| CAMERA_VERIFY_POSITION | true | Проверка стороны камеры |
| CAMERA_TIMESTAMP_MODE | sdk | Источник временных меток |

Размер исходного стереокадра по умолчанию: 1856 x 800.

Параметр CAMERA_SIDE определяет сторону робота,
а CAMERA_EYE — оптический канал внутри стереокамеры.

Изменение параметров .env не требует пересборки Docker-образа.

Файлы config/left.yaml и config/right.yaml содержат базовые
настройки узлов. При штатном запуске через Docker Compose
параметры передаются через аргументы launch-файла.

## Сборка Docker-образа

Выполняется из корневой директории репозитория:

```bash
docker build \
  --platform linux/arm64 \
  -f docker/Dockerfile.camera \
  -t go1-camera:arm64-dev \
  .
```

Параметр CMake GO1_CAMERA_CHECK_OPENCV управляет сборкой
аппаратного драйвера:

- ON — сборка исполняемого файла с Unitree Camera SDK.
- OFF — регистрация пакета без аппаратного драйвера
  для головного образа.

## Запуск на физическом роботе

Создать deploy/.env на основе deploy/.env.example.

Указать имя образа команды, выделенный ROS_DOMAIN_ID,
UID/GID пользователя, сторону камеры и номер устройства.

После получения доступа к оборудованию выполнить:

```bash
docker compose \
  --env-file deploy/.env \
  -f deploy/compose.yaml \
  -f deploy/compose.camera-hardware.yaml \
  --profile camera \
  up camera
```

На левом и правом Jetson используется одинаковый образ,
но различные значения CAMERA_SIDE.

Соответствие сторон IP-адресам 192.168.123.14 и
192.168.123.15 необходимо подтвердить на роботе.

## Синтетическое тестирование

После инициализации окружения ROS 2:

```bash
ros2 launch go1_cameras test_pair.launch.py
```

В другом терминале с тем же ROS_DOMAIN_ID:

```bash
ros2 run go1_cameras smoke_test.py
```

Для запуска одной синтетической камеры:

```bash
ros2 launch go1_cameras camera.launch.py \
  side:=right source:=synthetic
```

Проверка частоты публикации:

```bash
ros2 topic hz /camera/right/image_raw/compressed
```

## Особенности локального тестирования ARM64

При эмуляции ARM64 на компьютере без NVIDIA Jetson Runtime
штатная библиотека libdrm может быть недоступна.

На этапе сборки используется автоматическое временное
исправление в docker/build_workspace.sh.

Для локального запуска внутри тестового контейнера
необходимо выполнить:

```bash
mkdir -p /tmp/drm_test
ln -sfn \
  /usr/lib/aarch64-linux-gnu/libdrm.so.2.4.0 \
  /tmp/drm_test/libdrm.so.2

export LD_LIBRARY_PATH="/tmp/drm_test:$LD_LIBRARY_PATH"
```

Системные библиотеки итогового Docker-образа не изменяются.
На физическом Jetson необходимо проверить загрузку штатных
библиотек NVIDIA через NVIDIA Container Runtime.

## Статус разработки

Пройдены программные испытания AMD64 и ARM64, сборка
командного Docker-образа, smoke test, проверка entrypoint
и локальный запуск через Docker Compose.

Подробные результаты: docs/camera-driver-validation.md.

Аппаратный захват кадров, синхронизация времени, соответствие
сторон камер, производительность на Jetson и взаимодействие
с системой распознавания ArUco требуют проверки на роботе.

Синтетические испытания не являются доказательством
работоспособности физических камер.
