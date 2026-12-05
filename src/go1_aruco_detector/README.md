# go1_aruco_detector

C++-детектор ArUco для трех камер Unitree Go1.
Выполняется на головном Jetson Nano.

## Зависимости

- ROS 2 Humble
- OpenCV 4.5.0
- go1_interfaces
- go1_perception

## Входные топики

- /camera/left/image_raw/compressed
- /camera/right/image_raw/compressed
- /camera/front/image_raw/compressed

Тип: sensor_msgs/msg/CompressedImage.
QoS: best effort, volatile, depth=1.

## Выходные топики

- /perception/aruco/detections
- /perception/aruco/unique_ids

Тип: go1_interfaces/msg/MarkerDetections.

Первый топик публикует детектор, второй — marker_collector
из пакета go1_perception.

## Алгоритм

- Хранение последнего кадра каждой камеры.
- Поочередная обработка камер (round-robin).
- Декодирование JPEG непосредственно в grayscale.
- Распознавание ArUco средствами OpenCV.
- Сохранение исходного header изображения.
- Подтверждение ID существующим marker_collector.
- Сохранение уникальных ID в markers.json.

## Режимы распознавания

- single: исходное разрешение.
- dual: исходное разрешение и увеличение x2.
- adaptive: увеличение x2 при отсутствии обнаружений.

## Параметры по умолчанию

- mode: single
- process_fps: 10.0
- opencv_threads: 1
- max_pending_age_ms: 350
- confirmations: 3

По умолчанию используется DICT_4X4_50.
Идентификатор попытки и директория результатов
формируются автоматически, если не заданы явно.

## Запуск

    ros2 launch go1_aruco_detector aruco.launch.py \
      dictionary:=DICT_4X4_50 \
      attempt_id:=test_001 \
      output_dir:=/tmp/test_001

DICT_4X4_50 является тестовым словарем.
Словарь организаторов требует подтверждения.

## Проверенные результаты

Испытания проведены в ARM64-эмуляции.

- Сборка C++-детектора с OpenCV 4.5.0.
- Обработка 3252 синтетических кадров без ошибок.
- Получение ожидаемых ID 7, 23, 41.
- Распознавание ID 7 и 41 через драйверы боковых камер.
- Межконтейнерный обмен Cyclone DDS, ROS_DOMAIN_ID=34.
- Обработка записи RealSense D435.
- Сохранение markers.json.
- Запуск детектора и накопителя одним launch-файлом.
- Запись пяти топиков в rosbag2: 5017 сообщений.

Физические камеры, производительность на Jetson Nano
и качество распознавания на полигоне еще не проверены.

## Автоматический запуск

При запуске без аргументов:

    ros2 launch go1_aruco_detector aruco.launch.py

используется словарь DICT_4X4_50 и автоматически
генерируется attempt_id по времени UTC.

Результаты сохраняются в:

    /data/attempts/<attempt_id>/markers.json

Директория /data/attempts должна быть доступна для записи.

## Сборка отдельного образа компьютерного зрения

    docker build --platform linux/arm64 \
      --target head-vision \
      -f docker/Dockerfile.head \
      -t go1-head:vision-dev .

Образ включает RealSense, ArUco и Marker Collector,
но не включает FreeDog и остальные подсистемы управления.

## Аппаратная конфигурация

В deploy/.env.example по умолчанию установлены:

    ARUCO_ENABLE=true
    ARUCO_DICTIONARY=DICT_4X4_50
    ARUCO_ATTEMPT_ID=AUTO

При запуске аппаратного Compose параметры передаются
через dev.launch.py.

Отчет об испытаниях: docs/aruco-validation.md.
