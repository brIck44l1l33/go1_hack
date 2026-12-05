# go1_cameras

## Быстрый старт — тестирование без физического робота

Для запуска необходимы Git, Docker с поддержкой ARM64
и доступ к Registry организаторов.

На Windows рекомендуется использовать Docker Desktop и WSL2.

### 1. Клонирование репозитория

```bash
git clone -b feature/camera-driver \
  https://github.com/brIck44l1l33/go1_hack.git

cd go1_hack
```

### 2. Сборка Docker-образа

```bash
docker build \
  --platform linux/arm64 \
  -f docker/Dockerfile.camera \
  -t go1-camera:arm64-dev \
  .
```

Базовый образ организаторов загружается автоматически.
При необходимости следует авторизоваться в Registry:

```bash
docker login registry.cookcloud.ru
```

Все необходимые операции компиляции выполняются автоматически.

### 3. Запуск синтетических камер

В первом терминале:

```bash
docker run --rm -it \
  --platform linux/arm64 \
  --name go1-camera-test \
  -e ROS_DOMAIN_ID=155 \
  -e TEAM_ROS_DOMAIN_ID=155 \
  go1-camera:arm64-dev \
  bash -c '
    mkdir -p /tmp/drm_test
    ln -sfn /usr/lib/aarch64-linux-gnu/libdrm.so.2.4.0 /tmp/drm_test/libdrm.so.2
    export LD_LIBRARY_PATH="/tmp/drm_test:$LD_LIBRARY_PATH"

    exec ros2 launch go1_cameras test_pair.launch.py
  '
```

Будут запущены два узла, имитирующие левую и правую камеры.

Временное исправление libdrm необходимо для тестирования
в условиях эмуляции ARM64 на компьютере без Jetson Runtime.
На физическом роботе его применять не следует без диагностики.

ROS_DOMAIN_ID=155 используется только для локального тестирования.

### 4. Проверка работы драйвера

Во втором терминале подключиться к запущенному контейнеру:

```bash
docker exec -it go1-camera-test bash
```

Внутри контейнера выполнить:

```bash
source /opt/go1/source_ros.sh
source /opt/go1_ws/install/setup.bash

export ROS_DOMAIN_ID=155
export TEAM_ROS_DOMAIN_ID=155
export LD_LIBRARY_PATH="/tmp/drm_test:$LD_LIBRARY_PATH"

ros2 run go1_cameras smoke_test.py
```

Пример успешного результата:

```text
left: 50 frames, 10.00 Hz
right: 50 frames, 10.00 Hz
PASS: both compressed topics, headers and JPEG markers
```

Количество кадров и измеренная частота могут незначительно
отличаться в зависимости от производительности компьютера.

### 5. Дополнительная диагностика

```bash
ros2 node list
ros2 topic list
ros2 topic hz /camera/left/image_raw/compressed
```

Ожидаемые узлы:

- /go1_camera_left
- /go1_camera_right

Видеопотоки:

- /camera/left/image_raw/compressed
- /camera/right/image_raw/compressed

Для завершения тестирования нажать Ctrl+C в первом терминале.
Контейнер будет автоматически удалён, Docker-образ сохранится.

**Важно:** синтетическое тестирование подтверждает программную
работоспособность драйвера, но не подтверждает захват кадров
с физических камер Unitree Go1.

---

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
