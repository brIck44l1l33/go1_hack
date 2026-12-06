# go1_control — RL-политика на реальном Go1 Pro (C++)

Пакет запускает политику в формате unitree_rl_lab (`deploy.yaml` + `policy.onnx`) на реальном роботе.
По умолчанию — **Kp40-Task1** (`Unitree-Go1-Real-Flat-Kp40-Task1`, дообучение Kp40 под задание 1, Kp=40, Kd=1.0);
запасные: прежняя Kp40 — `models/kp40`, v6 — `models/v6_sim`;
подробности и SHA-256 — `models/MODEL_INFO.md`. Низкоуровневый обмен идёт **только через форк**
[free-dog-unitree-safety](https://github.com/Urika000/free-dog-unitree-safety):
`Go1Client.read_telemetry()` и `Go1Client.send_safe()` → `PositionLimit` → `PowerProtect` → UDP.

```text
                       go1_control_node (один процесс)
 /teleop/cmd_vel, /cmd_vel (Nav2) ──►
              ┌─────────────────────────────────────────────────────────┐
 ~/start  ──► │ поток управления, io_rate_hz (200 Гц)                    │
 ~/stop   ──► │  LowState ◄── Go1Client.read_telemetry()  ┐             │
 пульт    ──► │  Controller: подъём → политика 50 Гц → демпфирование    │ встроенный
              │   наблюдения ×5 истории · ONNX Runtime · фильтр целей  │ CPython +
              │  send_safe(12 целей, kp, kd, command_at) ──────────────┘ форк FreeDog
              └─────────────────────────────────────────────────────────┘
 /joint_states, /imu/data, ~/foot_force, ~/target, ~/phase ◄──
```

На C++ написано всё, кроме вызовов форка: разбор `deploy.yaml`, наблюдения с историей, инференс
ONNX, фильтр целей (границы, шаг ≤ 5°, проверка моментов — как при обучении), автомат состояний,
ROS 2. Форк — Python-пакет, и его защиту нельзя обходить, поэтому узел встраивает интерпретатор
CPython и вызывает `Go1Client` напрямую, без отдельного процесса и без DDS между политикой и приводами.
По схеме организаторов этот узел совмещает роли RL_model_driver и Lowlevel_driver.

> Одновременно с этим узлом **нельзя** запускать драйвер штатной походки (highlevel):
> команды идут либо в одну, либо в другую ноду.

## Фазы

| Фаза | Что отправляется | Как попасть |
|---|---|---|
| `idle` | ничего | старт узла; после срабатывания PowerProtect |
| `standing` | плавно (smoothstep) от текущей позы к `default_q` за `stand_duration`, затем выдержка `settle_duration` | `~/start`, пульт **L1+A**, `autostart` |
| `policy` | цели политики, пересчёт раз в `step_dt` (20 мс), между пересчётами повтор | автоматически после выдержки |
| `damping` | `kp=0`, `kd=damp_kd`: робот мягко опускается | `~/stop`, пульт **L2+B**, потеря телеметрии > `telemetry_lost_s`, исключение в политике, Ctrl+C (0.5 с демпфирования перед выходом) |

Если **PowerProtect** сработал, форк сам отправляет один кадр `mode=0` и блокирует сеанс.
Узел переходит в `idle` и пишет FATAL; дальше нужен перезапуск узла после осмотра робота.

## Параметры (config/go1_control.yaml)

| Параметр | По умолчанию | Смысл |
|---|---|---|
| `enable_motion` | **false** | `false` — сухой прогон: читается телеметрия, считается политика, публикуется `~/target`, но **ничего не отправляется** |
| `local_ip` / `local_port` | 192.168.123.16 / 8090 | адрес головного Jetson в сети `192.168.123.0/24` (`ip -br -4 addr`) |
| `peer_ip` / `peer_port` | 192.168.123.10 / 8007 | низкоуровневый MCU |
| `state_timeout`, `command_timeout`, `power_factor` | 0.02, 0.05, 9 | передаются в `Go1Client` (как в `CONFIG.json` форка) |
| `request_telemetry` | true | стартовый пакет `mode=0` раз в 1 с, пока MCU молчит (только `enable_motion=true`, только в idle/damping). Go1 не шлёт LowState без первого пакета |
| `kp`, `kd` | из deploy.yaml (Kp40-Task1 и Kp40: 40 / 1.0) | 3 числа — hip/thigh/calf; 12 — порядок SDK. Для Kp40-Task1 и Kp40 не задавать. **Только для запасной v6** (`models/v6_sim`) нужен `kd: [1.0, 2.0, 2.0]`: в симуляции демпфирование давало вязкое трение MJCF |
| `wz_trim` | 0.05 | добавка к wz при vx > 0.02 (рад/с, + влево): компенсация увода конкретной собаки. Меняется на ходу (`ros2 param set /go1_control wz_trim 0.0`, в телеуправлении `:trim`), с удержанием курса работает как прямая связь |
| `stand_kp`, `stand_kd` | 60, 2 (в yaml) | коэффициенты на подъёме. Под весом цель сустава поджимается к пределу момента (`clamp`), а не отбрасывается целиком, как у политики |
| `damp_kd` | [2, 2, 2] | демпфирование при остановке |
| `stand_duration`, `settle_duration` | 3.0, 1.0 с | подъём и выдержка |
| `command_source` | topic | `topic` — топики ниже; `remote` — стики пульта (левый: vx/vy, правый X: wz) |
| `teleop_cmd_topic` | /teleop/cmd_vel | телеуправление (ручной режим) и «пульс» оператора в режиме навигации |
| `nav_cmd_topic` | /cmd_vel | скорости Nav2; берутся только при `nav_enabled=true` и живом «пульсе» |
| `nav_enabled` | false | меняется на ходу (клавиша `n` телеуправления) |
| `cmd_timeout` | 0.5 с | нет `/teleop/cmd_vel` (и в навигации `/cmd_vel`) дольше — команда 0 (стоять) |
| `max_vx`, `max_vy`, `max_wz` | 0.6, 0.05, 0.8 | ограничение команд (поверх диапазонов из deploy.yaml) |
| `yaw_hold.enabled`, `.kp`, `.max_wz` | false, 1.5, 0.3 | удержание курса по IMU при `wz=0` — для коридора в задании 1 |
| `remote_stop_buttons`, `remote_start_buttons` | [L2, B], [L1, A] | комбинации пульта; `["none"]` — выключить |
| `io_rate_hz` | 200 | частота `send_safe`. **Не выше частоты LowState**: форк отвергает повторный `tick` |
| `rt_priority`, `cpu_core` | 0, -1 | SCHED_FIFO и привязка потока к ядру (для SCHED_FIFO — `--cap-add SYS_NICE`) |

Пустой список `[]` в YAML ROS 2 не поддерживает: чтобы взять значение из deploy.yaml,
**закомментируйте** строку.

## Топики и сервисы

| Имя | Тип | |
|---|---|---|
| `/teleop/cmd_vel` | geometry_msgs/Twist | телеуправление: vx, vy, wz |
| `/cmd_vel` | geometry_msgs/Twist | Nav2 (только в режиме навигации) |
| `~/start`, `~/stop` | std_srvs/Trigger | подъём+политика / демпфирование |
| `/joint_states` | sensor_msgs/JointState | q, dq, tauEst (порядок SDK) |
| `/imu/data` | sensor_msgs/Imu | кватернион, гироскоп, акселерометр |
| `~/foot_force` | std_msgs/Int16MultiArray | датчики стоп |
| `~/target` | sensor_msgs/JointState | цель: position = q, velocity = **kp**, effort = **kd** |
| `~/phase` | std_msgs/String (latched) | idle / standing / policy / damping |
| `~/stats` | std_msgs/String (JSON, 2 Гц) | фаза, enable_motion, stand_only, yaw_hold, отправки/отказы форка (с причиной), инференсы, отказы по моменту, клипы шага |
| `~/cmd_applied` | geometry_msgs/Twist | команда, которую реально получила политика (после ограничений и удержания курса) |

Параметры, которые меняются на ходу (`ros2 param set /go1_control <имя> true|false`):
`stand_only` — после подъёма держать стойку без политики (false — включить политику,
true во время политики — плавно вернуться в стойку), `yaw_hold.enabled` — удержание курса.

Раз в 2 с в лог выводится: фаза, отправлено/отвергнуто форком (с причиной), число
инференсов, отказы по моменту, обрезки шага, среднее и максимальное время такта.

## Сборка

Зависимости: ROS 2 Humble, `libyaml-cpp-dev`, `pybind11-dev`, `python3-dev` (3.10),
ONNX Runtime C++ (`-DONNXRUNTIME_ROOT=/opt/onnxruntime`), wheel форка для CPython 3.10.
Готовый образ для Jetson — `docker/Dockerfile.go1_control` в корне репозитория.

```bash
colcon build --packages-select go1_control --cmake-args -DONNXRUNTIME_ROOT=/opt/onnxruntime
```

## Проверка без робота

```bash
# 1) Совпадение с Python-контроллером go1_rl_controller (нужны numpy, pyyaml, onnxruntime)
python3 tools/policy_parity.py --replay install/lib/go1_control/go1_policy_replay \
    --py-src src/go1_rl_controller --models src/go1_control/models
# ожидается: PARITY OK (расхождение целей ~1e-7 рад)

# 2) Имитатор MCU по UDP: узел + настоящий форк, без железа
python3 tools/fake_mcu.py --listen 127.0.0.1:8007 --node 127.0.0.1:8090 --seconds 15 --press "10:0x220" &
ros2 launch go1_control go1_control.launch.py enable_motion:=true local_ip:=127.0.0.1 \
    params:=<yaml с peer_ip: 127.0.0.1 и autostart: true>
```
`--press "10:0x220"` — нажать L2+B на 10-й секунде (проверка аварийного останова).

## Sim2sim в MuJoCo (`tools/sim2sim_mujoco.py`)

Нужно: `pip install mujoco onnxruntime numpy pyyaml`, модель MuJoCo из
`go1-simulator-public/models/mujoco/unitree_go1/scene.xml`, для режима `udp` — ROS 2 Humble и форк FreeDog.
Привод в MuJoCo — как на роботе: `tau = kp (q* - q) - kd dq` с ограничением 23.7 / 35.55 Н·м,
вязкое трение MJCF 1/2/2 заменено на `--joint-damping` (по умолчанию 0.1).

**Режим `policy`** — политика внутри скрипта (эталон `go1_rl_controller`, совпадение с C++ проверено),
быстрее реального времени, набор вариантов рандомизации:
```bash
python3 tools/sim2sim_mujoco.py policy --mjcf <go1-simulator-public>/models/mujoco/unitree_go1/scene.xml \
    --models models --py-src <hack_sol>/src/go1_rl_controller --suite --out sim2sim.json
# --viewer — окно MuJoCo; --push — толчки; --yaw-hold — удержание курса, как в узле
```
Варианты: nominal, +1.5 кг на корпусе со смещением ЦМ, трение ×0.6, задержка 10 мс,
демпфирование суставов 0.3, Kp ×0.8, worst (всё вместе). Сценарии: stand, straight (0.35 м/с, 3 м),
turn (0.5 рад/с, 180°), arc (0.35 м/с, 0.1 рад/с, R = 3.5 м), task1 (весь сценарий задания 1).

**Режим `udp`** — MuJoCo изображает MCU робота, управляет **сам узел go1_control** (C++, форк, 200 Гц):
```bash
# терминал 1 (yaml: peer_ip: "127.0.0.1", autostart: true)
ros2 launch go1_control go1_control.launch.py enable_motion:=true local_ip:=127.0.0.1 params:=<yaml>
# терминал 2 — один сценарий за запуск, потом перезапустить узел
python3 tools/sim2sim_mujoco.py udp --mjcf .../scene.xml --models models --scenarios task1 --viewer
```

## Робот: проверка датчиков и телеуправление

Пошаговая инструкция — **`RUNBOOK.md`**: сборка и запуск образа, `go1 check` (датчики и связь,
собака не двигается; `--watch` — живая таблица, `--dry-run` — сухой прогон) и `go1 teleop`
(телеуправление с клавиатуры через SSH: задание 1 и просмотр работы политики).

Без робота обе программы проверяются с эмулятором MCU в MuJoCo:
`python3 tools/sim2sim_mujoco.py mcu --mjcf .../scene.xml --models models --viewer`
и узлом с `local_ip:=127.0.0.1`, `peer_ip: "127.0.0.1"` в yaml.

Средний такт на x86 — 0.6–0.7 мс, почти всё время уходит на Python-часть форка. На Jetson Nano
ожидается в несколько раз больше: смотрите `loop mean / max` в логе. Если max регулярно больше
периода (5 мс при 200 Гц), уменьшите `io_rate_hz` до 100: политика всё равно работает на 50 Гц.
