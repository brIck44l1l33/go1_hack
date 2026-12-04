# Локальная сборка и проверка контейнера на ПК

Инструкция для Linux-ПК с процессором x86_64/amd64. На хосте может быть Ubuntu: внутри контейнера используется Ubuntu 22.04 и ROS 2 Humble.

Цель — собрать пакеты проекта, проверить нативный FreeDog SDK и запустить ROS-профиль `dev`. Для этого не нужны физический робот, камеры, GPU, ROS на хосте или доступ к лабораторному NTP.

Полноценные управление роботом, Nav2 и драйверы камер ещё требуют интеграции. Эта проверка подтверждает работу программного каркаса на ПК, а не аппаратную готовность на Jetson.

## 1. Подготовить рабочий каталог

Откройте терминал **в корне последней версии репозитория**, где находятся `src/`, `docker/`, `config/` и `Makefile`.

Все команды с пометкой **«на хосте»** выполняются в обычном терминале ПК. Команды **«в контейнере»** — после `docker exec`.

На хосте:

```bash
uname -m
docker version
make check test
```

Ожидается:

- архитектура `x86_64`;
- `docker version` выводит сведения о Client и Server;
- проверки проекта заканчиваются успешно, тесты — строкой `OK`.

Если Docker сообщает об отсутствии прав на сокет, настройте доступ к Docker либо используйте `sudo` перед командами `docker`.

## 2. Подготовить базовый образ для ПК

Используем amd64-базу из `registry.cookcloud.ru`. Для сборки SDK добавим Python headers и поддержку venv.

На хосте:

```bash
docker build --platform linux/amd64 -t go1-pc-base:dev - <<'EOF'
FROM registry.cookcloud.ru/base_images/ros2-base-humble-amd64:v1.0.1

USER root

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       python3-dev python3-venv \
    && rm -rf /var/lib/apt/lists/*
EOF
```

Если Registry отвечает `unauthorized` или `denied`, авторизуйтесь выданной учётной записью и повторите сборку:

```bash
docker login registry.cookcloud.ru
```

Пароль и токен не записываются в исходники или Dockerfile.

## 3. Собрать образ проекта

На хосте, из корня репозитория:

```bash
docker build --platform linux/amd64 \
  -f docker/Dockerfile.head \
  --build-arg BASE_IMAGE=go1-pc-base:dev \
  --build-arg ROS_DISTRO=humble \
  --build-arg ROS_SETUP_FILE=/opt/ros/humble/setup.bash \
  -t go1-head:pc .
```

Здесь используются существующий `Dockerfile.head` и его аргументы: Jetson-база заменяется базой ПК, а путь ROS указывается для пакетной установки Humble в Ubuntu 22.04.

При сборке устанавливаются закреплённый FreeDog fork и его зависимости, компилируется native `robot_interface`, затем собираются ROS-пакеты. Первая сборка требует доступа к Registry, GitHub, apt-репозиториям и PyPI.

После успешной сборки:

```bash
docker image ls go1-head:pc
```

В списке должен присутствовать образ `go1-head` с тегом `pc`.

При сетевом сбое повторите ту же команду сборки после восстановления интернета: завершённые слои могут использоваться из кеша. Для повторной попытки не требуется `--no-cache`.

## 4. Запустить профиль dev — терминал №1

На хосте:

```bash
docker run --rm -it \
  --name go1-pc \
  -e ROS_DOMAIN_ID=42 \
  -e TEAM_ROS_DOMAIN_ID=42 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e HOST_UID="$(id -u)" \
  -e HOST_GID="$(id -g)" \
  go1-head:pc
```

Для этого теста используется отдельный домен `42`; оба значения DOMAIN_ID должны совпадать. Не переносите этот пример как назначение домена на физическом роботе: там используется значение организаторов.

Контейнер запускается в обычной Docker-сети, без `--network host`, проброса устройств и NVIDIA runtime. Все дальнейшие ROS-проверки выполняются **внутри этого же контейнера**. Подключать внешний RViz в данной проверке не требуется.

Команда по умолчанию запускает:

```text
ros2 launch go1_bringup dev.launch.py
```

В логах ожидается сообщение:

```text
Command source: disabled
```

`dev` запускает `command_gate` с отключённым источником команд. Узел публикует нулевой `/cmd_vel`. Он не создаёт соединение SDK с роботом.

**Оставьте терминал №1 работающим.**

## 5. Проверить SDK и ROS — терминал №2

Откройте второй терминал на хосте:

```bash
docker exec -it go1-pc bash
```

Теперь **внутри контейнера** подключите окружение:

```bash
source /opt/go1/source_ros.sh
source /opt/go1_ws/install/setup.bash
```

Эти две команды выполняются в каждой новой оболочке `docker exec`: переменные, установленные скриптом запуска другого процесса, не следует считать уже подключённым окружением новой оболочки.

Проверьте Python и импорт SDK:

```bash
python3 --version
python3 -c 'import robot_interface; from ucl.go1 import Go1Client; print("SDK import OK")'
```

Ожидается Python `3.10.x` и строка `SDK import OK`. Этот импорт не создаёт клиента и не отправляет команды.

Проверьте ROS:

```bash
ros2 node list
ros2 topic list
ros2 topic echo /cmd_vel --once
```

Ожидается узел `/command_gate`, топик `/cmd_vel` и сообщение с нулевыми значениями:

```yaml
linear:
  x: 0.0
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.0
```

Это основной критерий успешного запуска каркаса.

## 6. Дополнительно: проверить native SDK через loopback

Скрипт `tools/check_freedog_native.py` не включён в текущий head image, поэтому сначала скопируйте его с хоста в работающий контейнер.

На хосте, из корня репозитория:

```bash
docker cp tools/check_freedog_native.py go1-pc:/tmp/check_freedog_native.py
```

В подготовленной оболочке контейнера из раздела 5:

```bash
python3 /tmp/check_freedog_native.py
```

Ожидается строка:

```text
PASS: native SDK + adapter, PositionLimit, test hook and rejection latch; loopback only
```

Скрипт использует настоящий SDK и native Unitree Safety, синтетическую телеметрию и UDP только на `127.0.0.1`. Он проверяет ограничение целей, вызов тестового collision hook и блокировку после отказа. Тестовый hook не является геометрическим checker для реального робота.

## 7. Дополнительно: проверить накопитель ID меток

Это проверка получения сообщений и формирования списка ID. Детектор изображений ArUco здесь не запускается: данные публикуются вручную как синтетический тест.

В подготовленном терминале №2 внутри контейнера:

```bash
ros2 run go1_perception marker_collector --ros-args \
  -p attempt_id:=pc-test-01 \
  -p output_dir:=/tmp/go1-pc-markers-01 \
  -p confirmations:=1
```

Каталог должен быть новым: накопитель не перезаписывает предыдущую попытку. При повторении теста используйте новые `attempt_id` и `output_dir` либо новый контейнер.

`confirmations=1` выбран для проверки одним сообщением. Это не рекомендация для зачётного распознавания.

Откройте **терминал №3 на хосте**:

```bash
docker exec -it go1-pc bash
```

Внутри контейнера:

```bash
source /opt/go1/source_ros.sh
source /opt/go1_ws/install/setup.bash

ros2 topic pub --once \
  /perception/aruco/detections \
  go1_interfaces/msg/MarkerDetections \
  "{header: {stamp: {sec: 1, nanosec: 0}}, camera: left, ids: [7, 12, 7]}"

ros2 topic echo /perception/aruco/unique_ids \
  --once --qos-durability transient_local

cat /tmp/go1-pc-markers-01/markers.json
```

Ожидается итоговый список `ids: [7, 12]`; в JSON — `unique_ids` с теми же двумя значениями. Повтор `7` учитывается один раз.

Чтобы сохранить JSON до удаления контейнера, выполните **на хосте**:

```bash
docker cp go1-pc:/tmp/go1-pc-markers-01/markers.json /tmp/go1-pc-markers.json
```

## 8. Остановить контейнер

Нажмите `Ctrl+C` в терминале №1 или выполните на хосте:

```bash
docker stop go1-pc
```

Параметр `--rm` удалит контейнер после завершения. Образы `go1-pc-base:dev` и `go1-head:pc` останутся. Файлы, созданные только внутри контейнера, исчезнут; нужные результаты предварительно скопируйте на хост.

Для повторного запуска используйте команду из раздела 4.

## 9. После изменения исходников

В этом сценарии исходники включаются в образ через Dockerfile. Bind mount репозитория не настроен, поэтому изменения файлов на хосте не меняют уже запущенный контейнер.

После правок:

1. Выполните необходимые проверки проекта.
2. Остановите старый контейнер.
3. Повторите сборку `go1-head:pc` из раздела 3.
4. Запустите новый контейнер по разделу 4.

Базовый `go1-pc-base:dev` пересобирать после каждой правки исходников не требуется. Постоянная разработка с bind mount и сборкой `colcon` внутри рабочего контейнера — отдельный сценарий.

## 10. Типичные проблемы

| Симптом | Что проверить |
| --- | --- |
| `unauthorized` / `denied` при загрузке базы | Авторизацию `docker login registry.cookcloud.ru` и права чтения образа |
| SSL EOF, timeout, ошибки загрузки pip | Доступ к интернету из сборки. После восстановления повторить build. `No matching distribution` после SSL-сбоев не доказывает отсутствия закреплённой версии пакета |
| `python3.10-venv`/`venv`/`ensurepip` отсутствует | Базу из раздела 2 с `python3-venv`; убедиться, что в сборке передан `BASE_IMAGE=go1-pc-base:dev` |
| ROS setup не найден | Для ПК передан `ROS_SETUP_FILE=/opt/ros/humble/setup.bash`, а не Jetson-путь с `/install/` |
| Python SDK несовместим с интерпретатором | В контейнере CPython 3.10 и rclpy для него; используется amd64-база ПК |
| `Missing organiser Jetson entrypoint` | База должна содержать `/ros2_custom_entrypoint.sh`; в этой инструкции используется amd64-образ организаторов с этим entrypoint |
| Имя `go1-pc` уже занято | Посмотреть `docker ps -a`; остановить предыдущий тестовый контейнер. Если он остался после другого запуска, удалить только его командой `docker rm go1-pc` после остановки |
| `ros2: command not found` или пакет не найден | В новой оболочке выполнить обе команды `source` из раздела 5 |
| Узел не виден, `echo` ждёт без сообщений | Терминал №1 продолжает работать; все команды выполняются внутри `go1-pc`; DOMAIN_ID и RMW совпадают |
| Накопитель сообщает, что каталог существует | Использовать новый каталог и ID попытки |
| Правки кода не появляются в запуске | Пересобрать образ и создать новый контейнер по разделу 9 |

Для подробного вывода повторите команду сборки из раздела 3 с дополнительным флагом `--progress=plain`. Отключение проверки TLS не является частью этой инструкции.

## Результат проверки

Минимальная проверка считается успешной, если образ собран, SDK импортируется, `dev` запущен, узел `/command_gate` виден и публикует нулевой `/cmd_vel`.

Дополнительные проверки подтверждают native SDK loopback и работу накопителя ID. Они не подтверждают качество распознавания ArUco, автономную навигацию, GPU-инференс, ABI на Nano или безопасность физического управления.

Смежные инструкции: [общий запуск](runbook.md), [FreeDog SDK](freedog_sdk.md), [правила командной работы](../CONTRIBUTING.md). Справка Docker: [run](https://docs.docker.com/reference/cli/docker/container/run/), [exec](https://docs.docker.com/reference/cli/docker/container/exec/).
