# go1_control — RL-политика на реальном Go1 Pro (C++)

Пакет запускает ту же политику, что `go1_rl_controller` (формат `deploy.yaml` + `policy.onnx`
из unitree_rl_lab), но на реальном роботе. Низкоуровневый обмен идёт **только через форк**
[free-dog-unitree-safety](https://github.com/Urika000/free-dog-unitree-safety):
`Go1Client.read_telemetry()` и `Go1Client.send_safe()` → `PositionLimit` → `PowerProtect` → UDP.

```text
                       go1_control_node (один процесс)
 /cmd_vel ──► ┌─────────────────────────────────────────────────────────┐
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
| `request_telemetry` | false | стартовый пакет `mode=0`, если MCU молчит. Только на закреплённом роботе |
| `kp`, `kd` | из deploy.yaml; `kd: [1, 2, 2]` | 3 числа — hip/thigh/calf; 12 — порядок SDK. **Для v6** нужен `kd: [1.0, 2.0, 2.0]`, иначе суставы без демпфирования (в симуляции его давало вязкое трение MJCF). **Для политики, обученной с реальными Kp/Kd**, строку `kd` закомментируйте |
| `stand_kp`, `stand_kd` | как `kp`, `kd` | коэффициенты на подъёме |
| `damp_kd` | [2, 2, 2] | демпфирование при остановке |
| `stand_duration`, `settle_duration` | 3.0, 1.0 с | подъём и выдержка |
| `command_source` | topic | `topic` — `/cmd_vel`; `remote` — стики пульта (левый: vx/vy, правый X: wz) |
| `cmd_timeout` | 0.5 с | нет `/cmd_vel` дольше — команда 0 (стоять) |
| `max_vx`, `max_vy`, `max_wz` | 0.6, 0.2, 0.8 | ограничение команд (поверх диапазонов из deploy.yaml) |
| `yaw_hold.enabled`, `.kp`, `.max_wz` | false, 1.5, 0.3 | удержание курса по IMU при `wz=0` — для коридора в задании 1 |
| `remote_stop_buttons`, `remote_start_buttons` | [L2, B], [L1, A] | комбинации пульта; `["none"]` — выключить |
| `io_rate_hz` | 200 | частота `send_safe`. **Не выше частоты LowState**: форк отвергает повторный `tick` |
| `rt_priority`, `cpu_core` | 0, -1 | SCHED_FIFO и привязка потока к ядру (для SCHED_FIFO — `--cap-add SYS_NICE`) |

Пустой список `[]` в YAML ROS 2 не поддерживает: чтобы взять значение из deploy.yaml,
**закомментируйте** строку.

## Топики и сервисы

| Имя | Тип | |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | vx, vy, wz |
| `~/start`, `~/stop` | std_srvs/Trigger | подъём+политика / демпфирование |
| `/joint_states` | sensor_msgs/JointState | q, dq, tauEst (порядок SDK) |
| `/imu/data` | sensor_msgs/Imu | кватернион, гироскоп, акселерометр |
| `~/foot_force` | std_msgs/Int16MultiArray | датчики стоп |
| `~/target` | sensor_msgs/JointState | цель: position = q, velocity = **kp**, effort = **kd** |
| `~/phase` | std_msgs/String (latched) | idle / standing / policy / damping |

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

## Первый запуск на роботе — по шагам

1. **Робот на подвесе**, лапы свободны, рядом человек с пультом. Робот в низкоуровневом режиме
   (как показали организаторы).
2. Сухой прогон: `enable_motion:=false`. Проверить, что идёт телеметрия
   (`ros2 topic hz /joint_states` ≈ 50 Гц), углы в `/joint_states` соответствуют позе, гравитация
   в `/imu/data` направлена вниз. В логе `no-state` не растёт.
3. `ros2 service call /go1_control/start std_srvs/srv/Trigger` в сухом прогоне: в `~/target`
   видно, как цели плавно идут к стойке, затем политика. Отказы по моменту здесь нормальны —
   суставы не двигаются.
4. На подвесе с `enable_motion:=true`: старт (L1+A) → подъём → политика с `/cmd_vel = 0`.
   Сразу проверить, что **L2+B** переводит в демпфирование. Смотреть на дрожание: если суставы
   «звенят», уменьшить `kp` (например `[80, 80, 80]`), `kd` не трогать.
5. На полу, на минимальной скорости: `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"`.
6. Только после этого — сценарий задания 1 (при необходимости `yaw_hold.enabled: true`).

Средний такт на x86 — 0.6–0.7 мс, почти всё время уходит на Python-часть форка. На Jetson Nano
ожидается в несколько раз больше: смотрите `loop mean / max` в логе. Если max регулярно больше
периода (5 мс при 200 Гц), уменьшите `io_rate_hz` до 100: политика всё равно работает на 50 Гц.
