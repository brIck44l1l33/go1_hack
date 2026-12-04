# Актуальный FreeDog SDK: Urika000/free-dog-unitree-safety

Источник, предоставленный для очного этапа: https://github.com/Urika000/free-dog-unitree-safety.
Просмотрена и закреплена ревизия **`b91bb9d87c0e7d1e00c0c14c43b301fe324ca619`**. Единственный источник версии для
сборки — `config/freedog_sdk.lock.json`; runtime-конфигурация и манифест релиза
должны соответствовать этому lock. Старая ссылка cyberbanana777 остаётся только
в историческом снимке документации организаторов и не используется как зависимость.

## Реальный API и обязанности приложения

| API | Семантика закреплённого кода | Как используется в проекте |
| --- | --- | --- |
| `Go1Client(local=..., peer=..., state_timeout=..., command_timeout=..., power_factor=..., collision=...)` | Одна low-level UDP-сессия, таймеров приложения не создаёт | Единственный владелец SDK в go1_driver |
| `read_telemetry()` | Свежий LowState или None; не отправляет стартовый пакет | `LowLevelSession.read_state()` |
| `send_safe(commands, command_at=...)` | 12 motorCmd, свежесть, CRC/sender/tick, PositionLimit, PowerProtect, подключённый collision hook, сериализация/UDP | Единственный путь активных low-level команд |
| `SendResult.SENT` | Кадр передан локальному сокету | Не подтверждает доставку/исполнение MCU |
| `SendResult.POWER_TRIPPED` | Попытка отправки одного аварийного кадра и latch сессии | Прекратить активные отправки, не пересоздавать клиента автоматически |
| `Rejected` | Команда отклонена, активный пакет не сформирован | Адаптер блокирует дальнейшие активные вызовы до разбирательства |
| `request_telemetry()` | Явный стартовый mode=0 пакет; может изменить режим приводов | Только отдельный явный запрос с разрешением, никогда при connect/read |
| `close()` | Закрытие сокета без отправки | Не является физической остановкой |

Low-level адрес из SDK: `192.168.123.10:8007`, High-level — `192.168.123.161:8082`.
Локальный IP берётся с реального интерфейса головы, не подставляется из примера.
Начальные значения таймаутов и power_factor в `config/freedog_connection.example.json`
взяты из SDK-примера и ещё требуют измерений. `enable_motion` по умолчанию false.

Порядок 12 целей: FR, FL, RR, RL; в каждой лапе hip, thigh, calf. Поля `motorCmd`:
`mode=10`, `q`, `dq`, `tau`, **`Kp`**, **`Kd`**. ROS-поля kp/kd преобразуются с учётом
регистра. URDF-имена приводятся к этому порядку явным mapping, а не порядком прихода.

`command_at` — исходная метка команды в **локальном monotonic clock**. Её нельзя
обновлять на каждом send, подменять ROS stamp или переносить между Jetson как будто
monotonic у них общий. Будущий ROS-драйвер проверяет исходный Header.stamp, учитывает
возраст в очереди/время inference и переводит его в локальный monotonic domain.
Callback arrival сам по себе не доказывает свежесть источника. SDK дополнительно
требует новый tick LowState на активную отправку.

В `src/go1_driver/go1_driver/protected_low_level.py` реализованы неизменяемые
`JointTargets` и `LowLevelSession`. Импорт не открывает сокеты. Активная сессия
требует доступный collision checker до создания клиента; по умолчанию режим пассивный.
Адаптер передаёт исходный command_at и checker в SDK, не реализует собственную копию
PositionLimit/PowerProtect и не имеет fallback на сырой UDP. Отказ/ошибка отправки
или POWER_TRIPPED блокируют дальнейшие активные вызовы.

Это **не полный ROS-драйвер**: штатный backend, scheduler, heartbeat, ROS callbacks,
проверенный stop и аппаратная блокировка доступа ещё не реализованы. Аппаратные launch
остаются блокированными. `block_motion()` запрещает отправку локально; он не передаёт
роботу команду остановки. Закрытие процесса/контейнера также не доказывает безопасный stop.

## Защита суставов и самоколлизий

Новая ревизия содержит реальный native Unitree Safety: `PositionLimit` и
`PowerProtect`. Старое утверждение об отсутствии safety к этому форку не относится.
Но **PositionLimit не является геометрической защитой от самоколлизий**.

Код SDK принимает необязательный объект `collision`:

- `available` — доступность проверки;
- `check_path(start, target)` — проверка перехода между двумя векторами из 12 q;
- SDK передаёт в hook цели **после PositionLimit**, до отправки обычной активной команды.

Готовый геометрический checker/модель робота в этом API не предоставлены. В проекте
hook обязателен для активного low-level режима, checker вида «всегда True» не допускается.
Настоящие геометрия, калибровки и проверка перехода остаются отдельной задачей.
`freedog_safety_api_reviewed=true` отмечает чтение кода; `sdk_safety_verified` и
`self_collision_checker_verified` остаются false до реальной приёмки.

PowerProtect зависит от частоты вызова. Срабатывание ведёт к latch и одиночному UDP
аварийному пакету, без подтверждения доставки. Сам fork не гарантирует остановку при
потере связи/зависании. Stop/аварийная остановка и watchdog проверяются отдельно.
Для штатной походки применяется отдельный high-level API; он не проходит low-level
send_safe. Нельзя использовать raw lowCmd/UDP для обхода обязательной защиты.

## Python, native binding и Jetson

Исходный пакет требует Python **>=3.10**, штатный installer/релизные wheel ориентированы
на **CPython 3.10**. Native `robot_interface` строится из официального Unitree SDK
`4539a6c10dfbc9781cea6fcb7d51bc6ddc6f71e1`. Один импорт `ucl` не доказывает наличие
native binding. Обычная установка sdist/VCS без сборки binding недостаточна.

В просмотренном README заявлен beta.3, но pyproject в закреплённом commit содержит
**0.1.0b2**. Поэтому сборка фиксирует исходный commit и проверяет его metadata,
не конструирует wheel URL по тексту README. Upstream native-wheels doc указывает
GLIBC_2.32 / GLIBCXX_3.4.29 для опубликованных cp310 wheel. Их нельзя считать готовой
зависимостью для Bionic/JetPack 4.x.

Выбранный способ — сборка SDK **из закреплённых исходников в целевом head image**:

1. База должна иметь CPython 3.10 и rclpy, собранный для того же интерпретатора,
   compiler/Python headers и venv. Dockerfile добавляет build-essential, libboost-dev
   и libmsgpack-dev; готовый Python/rclpy 3.10 должен быть в базовом образе. Само наличие source-built Humble в базе этого не доказывает.
2. `docker/install_freedog_sdk.py` проверяет Python/rclpy **до загрузки зависимостей**.
   При несовместимости build прерывается. Автоматической установки чужого wheel или
   переключения Jetson-базы на generic Ubuntu 22.04 нет.
3. Из lock загружаются fork и native Unitree SDK по полным SHA, build tools — по версиям.
4. Python-часть и native binding устанавливаются в `/opt/go1-sdk/python`; build venv
   временный и не вмешивается в setuptools/colcon ROS-среды.
5. Проверяется импорт robot_interface, API и офлайн-вызов PositionLimit без UDP.
   Provenance записывается в `/opt/go1-sdk/manifest.json`, лицензия Unitree сохраняется.
6. `docker/source_ros.sh` добавляет runtime-каталог SDK после ROS/DDS overlay.

Если имеющаяся Bionic Jetson-база использует Python <3.10 или другой rclpy ABI,
понадобится совместимая производная база с пересобранным ROS/Python. Другой вариант
архитектуры — отдельно согласованный процесс SDK с явным IPC, но он здесь не реализован.
Совместимость GPU/L4T и реальное время цикла проверяются на Nano. Camera image с
OpenCV 4.1.1 не изменяется и новый SDK в него не устанавливается.

## Проверки и критерий готовности

`make check test` проверяет lock/config/release SHA и логику адаптера с подменным
SDK API, без UDP к роботу. Эти тесты не аттестуют native Unitree Safety или геометрию.
До движения нужны сборка head image, импорт SDK/rclpy на Nano, реальный checker,
частотные измерения, проверка freshness/stop/watchdog и согласованное окно робота.


Протокол реально выполненных проверок — [freedog_validation.md](freedog_validation.md).
После установки SDK `python tools/check_freedog_native.py` запускает только loopback.
CI job sdk-native собирает binding с ROS Python и выполняет этот тест на amd64;
он не заменяет проверку Bionic/Nano и настоящей геометрии.
