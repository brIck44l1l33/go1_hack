# Задание 2 на нашей RL-походке: запуск и порядок выполнения

Карта лабиринта, локализация, Nav2, обход стен с ArUco-метками и запись rosbag.
Робот ходит нашей политикой (`go1_control`): по ТЗ за это +5 баллов к заданию 2.

## 1. Что где работает

| Машина | Контейнер (образ) | Что внутри |
|---|---|---|
| Корпусный Jetson .14 | `cam` (`go1-camera:task2`) | драйвер одной боковой камеры → `/camera/<side>/image_raw/compressed` |
| Корпусный Jetson .15 | `cam` (`go1-camera:task2`) | драйвер второй боковой камеры |
| Головной Jetson | `go1_control` (`go1_control:task2`) | **RL**: политика 50 Гц, FreeDog с защитами; `/teleop/cmd_vel` — телеуправление, `/cmd_vel` — Nav2 |
| Головной Jetson | `field` (`go1-field:task2`) | **навигация**: лидар D500, scan_adapter, RF2O, slam_toolbox (карта) / AMCL + Nav2 + `mission_runner` |
| Головной Jetson | `vision` (`go1-vision:task2`) | **камера**: RealSense D435 + детектор ArUco + накопитель уникальных ID (`markers.json`) |
| Ноутбук | `viewer` (`go1-viewer:amd64`) | RViz2 (карта, локализация, costmap, маршрут, 3 видеопотока), запись rosbag |

Топики скоростей:

```
телеуправление ──/teleop/cmd_vel──►┐
                                   go1_control ──► приводы
Nav2 (controller_server) ─/cmd_vel─►┘   (режим n: берёт /cmd_vel, пока жив «пульс» /teleop/cmd_vel)
```
В ручном режиме `/cmd_vel` игнорируется — пробел в телеуправлении всегда останавливает собаку.
Выход из телеуправления или обрыв SSH → через 0.5 с команда 0 (собака стоит).

Цель из RViz: инструмент **2D Goal Pose** публикует `/mission/final_goal` → `mission_runner`
по очереди едет на точки обследования (`waypoints.yaml`, боком к стенам с метками), стоит в каждой
`dwell` секунд, затем едет к финальной позе. Кнопки панели «Navigation 2» для зачёта не использовать.

## 2. Сборка образов (на ноутбуке, один раз)

```bash
# один раз: эмуляция arm64
docker run --privileged --rm tonistiigi/binfmt --install arm64

# из корня go1_hack
docker buildx build --platform linux/arm64 -f docker/Dockerfile.go1_control -t go1_control:task2 --load .
docker buildx build --platform linux/arm64 -f docker/Dockerfile.head --target head-vision -t go1-vision:task2 --load .
docker buildx build --platform linux/arm64 -f docker/Dockerfile.camera -t go1-camera:task2 --load .

# из папки extensions/go1_field
docker buildx build --platform linux/arm64 -t go1-field:task2 --load .
docker build -f viewer/Dockerfile -t go1-viewer:amd64 .          # ноутбук, amd64
```
Перенос на Jetson — как раньше (`docker save … | gzip | ssh … 'gunzip | docker load'`) или push/pull
через `registry.cookcloud.ru` в namespace команды. `go1-camera` — на .14 и .15, остальные три — на голову.

Проверка без робота (в образе `go1-field`): `tests/run.sh` — синтетический лидар, карта, Nav2 на
штатной походке и задание 2 на RL-конфиге с `mission_runner`.

## 3. Подготовка (один раз на площадке)

1. Наша команда: `ROS_DOMAIN_ID=34`, словарь ArUco `DICT_4X4_50` (он же стоит по умолчанию в `vision`).
   Тесты (`tests/run.sh`) запускать в **другом** домене (например 134), не в 34.
2. **Время.** Chrony на всех 4 машинах по `docs/network_and_time.md` (`chronyc tracking`). Иначе TF
   между головой и ноутбуком «из будущего» и Nav2/RViz сыплют ошибками.
3. **DDS.** Скопировать `extensions/go1_field/cyclonedds/robot.xml` в `~/cyclonedds.xml` на голову, .14 и .15
   (имя интерфейса сети робота: `ip -br a`, обычно `eth0`). На ноутбук — `laptop.xml` со своим интерфейсом.
   Если ноутбук подключён к голове по Wi-Fi — на голову `head_wifi.xml` (eth0 + wlan0).
4. **Сеть ноутбука.** С ноутбука: `ping 192.168.123.14`. Если не отвечает, то видео боковых камер
   на ноутбук не придёт (DDS не маршрутизируется). Тогда либо кабель в сеть робота
   (`sudo ip addr add 192.168.123.51/24 dev <iface>`), либо запись bag на голове (п. 9) и спросить
   организаторов, как их ПК для RViz должен видеть сеть робота.
5. **Положение лидара** относительно центра корпуса: x вперёд, y влево, z вверх (м), поворот вокруг
   вертикали yaw (рад; если лидар смотрит назад — 3.14). Записать: `LASER=x,y,z,0,0,yaw`.

На каждой машине в шелле (ниже используется во всех командах):
```bash
export D=34
DDS="-e ROS_DOMAIN_ID=$D -e TEAM_ROS_DOMAIN_ID=$D -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
     -e CYCLONEDDS_URI=file:///cyclonedds.xml -v $HOME/cyclonedds.xml:/cyclonedds.xml:ro"
```

## 4. Боковые камеры (корпусные Jetson)

На каждой из .14 и .15 (`ssh unitree@192.168.123.14`):
```bash
ls /dev/video*; sudo fuser -v /dev/video*     # камеру не должен держать штатный процесс Unitree
# какая камера на этой плате: позиция в логе, 3 = левая, 4 = правая
docker run --rm -it --network host --runtime nvidia --privileged --ipc host -v /dev:/dev $DDS go1-camera:task2 \
  ros2 launch go1_cameras camera.launch.py side:=left device_node:=0 verify_position:=false
# постоянный запуск с правильными side и device_node (проверка позиции включена)
docker run -d --name cam --restart unless-stopped --network host --runtime nvidia --privileged --ipc host -v /dev:/dev $DDS \
  go1-camera:task2 ros2 launch go1_cameras camera.launch.py side:=<left|right> device_node:=<N>
```
Если штатный процесс держит камеру — `sudo kill <pid>` (после перезагрузки платы повторить).

## 5. Головной Jetson

Робот в низкоуровневом режиме (пульт: L2+A, L2+A, L2+B, L1+L2+START — как в задании 1).
Ядро 3 — только RL; навигация и камера — на ядрах 0–2.

```bash
# RL
docker run -d --name go1_control --network host --cpuset-cpus=3 --cap-add SYS_NICE --ulimit rtprio=99 $DDS \
  go1_control:task2 enable_motion:=true local_ip:=192.168.123.200 wz_trim:=0.05 cpu_core:=3 rt_priority:=50

# навигация: в главном процессе — драйвер лидара (работает всё время; карта и Nav2 — через docker exec)
ls -l /dev/serial/by-id/          # порт D500, ниже /dev/ttyUSB0
mkdir -p ~/maps ~/bags ~/attempts
docker run -d --init --name field --network host --cpuset-cpus=0-2 $DDS \
  --device /dev/ttyUSB0:/dev/ttyUSB0:r -v $HOME/maps:/maps -v $HOME/bags:/bags \
  go1-field:task2 ros2 launch go1_lidar lidar.launch.py

# камера: RealSense + ArUco; каждый (пере)запуск = новая попытка, своя папка ~/attempts/attempt_*/markers.json
docker run -d --name vision --network host --cpuset-cpus=0-2 \
  --device-cgroup-rule='c 189:* rmw' -v /dev/bus/usb:/dev/bus/usb \
  -v $HOME/attempts:/data/attempts -e HOST_UID=$(id -u) -e HOST_GID=$(id -g) $DDS \
  go1-vision:task2 ros2 launch go1_aruco_detector vision.launch.py dictionary:=DICT_4X4_50
```
Проверки:
```bash
docker logs --tail 20 go1_control                       # telemetry OK; «loop … budget» < 70 %
docker exec field field ros2 topic hz /scan             # ~10 Гц
docker exec field field ros2 topic hz /camera/left/image_raw/compressed   # и right, front
docker logs --tail 20 vision                            # rx/processed по трём камерам
docker exec field field ros2 topic echo /perception/aruco/unique_ids     # поднести распечатанную метку
top / tegrastats                                         # CPU: если go1_control жалуется на бюджет —
                                                         # vision: process_fps:=3.0 front_profile:=640x480x6
```

## 6. Ноутбук: RViz

```bash
xhost +local:
docker run -it --rm --name viewer --network host -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -e ROS_DOMAIN_ID=$D -e CYCLONEDDS_URI=file:///cyclonedds.xml -v $HOME/cyclonedds.xml:/cyclonedds.xml:ro \
  -v $HOME/bags:/bags go1-viewer:amd64
```
(чёрный экран/ошибки OpenGL — добавить `-e LIBGL_ALWAYS_SOFTWARE=1`.)
В RViz: карта, costmap, лидар, AMCL, маршрут, точки обследования (фиолетовые стрелки), три видео.
Инструменты сверху: **2D Pose Estimate** (начальная поза), **2D Goal Pose** (первый — финальная цель
`/mission/final_goal`), второй **2D Goal Pose** — точка обследования `/mission/waypoint`.

Телеуправление (отдельный терминал, держать открытым всю работу):
```bash
ssh -t <user>@<голова> docker exec -it go1_control go1 teleop --vx 0.2 --wz 0.3
```
`t` встать · `1/2/3` прямая/разворот/дуга · `w/s a/d` скорость · пробел стоять · `x` лечь ·
`n` навигация (скорости от Nav2) · `q` выход. Аварийно — пробел/`x` или пульт L2+B.

## 7. Карта (на тренировке)

```bash
docker exec -it field field mapping scan_timeout:=3.0       # SLAM; лидар уже работает в контейнере
```
- В телеуправлении `t`, затем медленно пройти **все коридоры и центральную часть**: 0.2 м/с, развороты
  0.3 рад/с, без резких поворотов. Белых «дыр» на карте в RViz быть не должно (5 баллов; цель в
  неизвестной области Nav2 не планирует).
- Если в логе «Scan gap … latched» — карту сохранить нельзя доверять: Ctrl+C и снять заново.
- Сохранить на **стоящей** собаке (в другом терминале), потом Ctrl+C в окне картографии:
  ```bash
  docker exec field field save --output /maps/maze_01      # ~/maps/maze_01/map.{yaml,pgm}
  ```
- В `map.yaml` должно быть `free_thresh: 0.196` (новый `field save` так и пишет). С `0.25` серые
  «неизвестные» клетки загружаются как свободные.
- **Стереть с карты переставляемые препятствия центральной части** (перед зачётом их двигают):
  скопировать `map.pgm` на ноутбук (`scp`), в GIMP закрасить их белым (стены не трогать), вернуть.
  Новые положения препятствий Nav2 увидит лидаром.
- Запомнить точку и направление старта картографии: это начало координат карты (`initial_pose 0,0,0`).

## 8. Точки обследования (на тренировке, один раз)

Запустить навигацию (п. 9, шаги 1–2), затем на каждую метку центральной части (и на коридорные,
мимо которых маршрут не проходит) поставить точку: собака **боком к стене**, 0.5–0.8 м до неё,
чтобы метка была в кадре боковой камеры (проверить по видео в RViz).

`docker exec` не проходит через entrypoint, поэтому ROS-команды в контейнере `field` — через обёртку `field`.

Вариант А — подвести собаку телеуправлением и записать её текущую позу:
```bash
docker exec field field ros2 run go1_field_mission waypoint_tool add --file /maps/maze_01/waypoints.yaml --name c1 --dwell 3
```
Вариант Б — ставить стрелки вторым инструментом 2D Goal Pose в RViz:
```bash
docker exec -it field field ros2 run go1_field_mission waypoint_tool listen --file /maps/maze_01/waypoints.yaml
```
`waypoint_tool list|pop --file …` — показать / удалить последнюю. Порядок в файле = порядок обхода:
выстроить так, чтобы маршрут шёл без возвратов. Файл перечитывается при каждой новой цели.

## 9. Навигация (тренировка и зачёт)

1. Навигация с картой (окно держать открытым):
   ```bash
   docker exec -it field field navigation map:=/maps/maze_01/map.yaml laser_mount:=$LASER \
     initial_pose:=0,0,0 waypoints:=/maps/maze_01/waypoints.yaml
   ```
   `initial_pose` — если собака стоит там же и так же, как при старте картографии; иначе без него и
   задать позу в RViz инструментом 2D Pose Estimate. Проверить: скан лёг на стены.
2. Телеуправление: `t` (встать), затем **`n`** (навигация). Собака стоит — цели ещё нет.
3. RViz → **2D Goal Pose** (первый) → финальная поза. `mission_runner` защёлкивает её
   (повторные цели игнорируются), объезжает точки и едет к финишу. Статус:
   ```bash
   docker exec field field ros2 topic echo /mission/status
   ```
4. Следующая тренировочная попытка без перезапуска:
   `docker exec field field ros2 service call /mission_runner/reset std_srvs/srv/Trigger`
   (если миссия ещё идёт — сначала `…/mission_runner/abort`).
5. Настройка без пересборки: скопировать `navigation.yaml` из образа, поправить и подключить
   `-v $HOME/navigation.yaml:/opt/field/install/share/go1_field_navigation/config/navigation.yaml:ro`
   при `docker run` контейнера `field`. Главное: `desired_linear_vel` (0.3), `rotate_to_heading_angular_vel`
   (0.5), `inflation_radius` (0.35), `footprint` (0.70×0.38), `xy_goal_tolerance` (0.15).

### Зачётная попытка (ТЗ п. 4.2)

1. Организаторы переставили препятствия и заменили метки. `docker restart vision` — новая попытка,
   новая папка `~/attempts/attempt_*`.
2. Собака на старте; навигация запущена (шаг 1), локализация совпадает со стенами.
3. Запуск записи (ноутбук, если видит боковые камеры; иначе на голове):
   ```bash
   docker exec -it viewer record_attempt /bags        # или: docker exec -it field record_attempt /bags
   ```
4. Телеуправление: `t`, `n`. **Руки от клавиатуры.**
5. При судье: RViz → 2D Goal Pose → финальная поза. После начала движения — никаких действий,
   разрешена только аварийная остановка (пробел / `x` / L2+B).
6. `DONE` в `/mission/status`, собака стоит → Ctrl+C в записи bag.
7. Список меток для судьи:
   ```bash
   cat ~/attempts/$(ls -t ~/attempts | head -1)/markers.json     # последняя попытка
   ```
8. Bag — в Nextcloud (`cloud.lab.home.arpa`).

Состав bag (`record_attempt`): `/cmd_vel` (команды Nav2), `/teleop/cmd_vel`, `/go1_control/cmd_applied`,
`/tf`, `/tf_static`, `/odom`, `/amcl_pose`, `/map`, `/scan`, `/mapping/scan`, costmap'ы и их updates,
`/plan`, `/local_plan`, три сжатых видеопотока, `/perception/aruco/detections`,
`/perception/aruco/unique_ids`, `/mission/*`.

## 10. Если что-то не так

| Симптом | Что делать |
|---|---|
| Nav2 «Failed to bring up all requested nodes» | лидар не шлёт `/scan` (`docker logs field`); перезапустить навигацию после появления скана |
| Цель отклонена / «no valid path» | цель в неизвестной или занятой области карты; карта с дырами — доснять |
| Собака стоит, Nav2 едет в RViz | не нажата `n` (статус ждёт «navigation mode»), или телеуправление закрыто |
| Крутится у стены, «collision ahead» | уменьшить `inflation_radius`/`footprint`, точку отодвинуть от стены |
| Метки не находятся | словарь; видно ли метку в RViz; `dwell` больше; `mode:=adaptive` в vision |
| Ложные ID (−1 балл каждый) | `confirmations:=5` в vision |
| `go1_control`: budget > 70 % | снизить нагрузку vision (`process_fps:=3.0`, `front_profile:=640x480x6`) |
| Нет видео боковых камер на ноутбуке | п. 3.4: сеть; запись bag на голове |

Штатная походка (запасной вариант, ТЗ п. 4.1): `field stock local_ip:=…` слушает `/cmd_vel`;
навигация для неё — `gait:=stock`. **Никогда вместе с `go1_control`** (у приводов один владелец;
переход из низкоуровневого режима обратно — только перезагрузкой робота).
