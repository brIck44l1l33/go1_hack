# Проверка актуального FreeDog fork

Дата: 04.12.2026. SDK commit: `b91bb9d87c0e7d1e00c0c14c43b301fe324ca619`.
Native Unitree commit: `4539a6c10dfbc9781cea6fcb7d51bc6ddc6f71e1`.

## Что выполнено

- 32 теста проекта прошли под CPython 3.10.22; логика адаптера проверена с подменным SDK API.
- В отдельном venv собран настоящий robot_interface через install.sh закреплённого SDK.
  Для компиляции использованы заголовки Boost/msgpack, извлечённые во временный каталог.
  Проверочная среда — Linux x86_64, CPython 3.10.22; это не образ Bionic/Jetson.
- Собственный набор SDK: 16 тестов, 15 успешны, 1 пропущен. Пропущен real_state_mapping,
  поскольку реальный capture LowState не предоставлен. Использовались синтетические
  данные и loopback; обращения к сети робота не выполнялись.
- `tools/check_freedog_native.py` прошёл с реальными Go1Client и native Unitree Safety:
  packet/PositionLimit, передача clamped целей в тестовый geometry hook, отказ и latch.
  Все UDP endpoints скрипта фиксированы на 127.0.0.1. TestGeometry — тестовая подмена,
  не готовая защита от самоколлизий.
- Shell syntax, Python syntax и lock/config/release SHA проверены.

## Воспроизведение

В подготовленном CPython 3.10 окружении с native SDK:

```bash
python tools/check_freedog_native.py
python -m unittest discover -s tests -v
```

Собственные тесты SDK запускаются из его pinned checkout после установки зависимостей:

```bash
python -m unittest discover -s tests -v
```

CI содержит отдельный sdk-native job: source install с rclpy в Ubuntu 22.04/Humble,
затем loopback. Его GitHub-запуск здесь не выполнялся. Dockerfile/ROS-сборка и ABI
на целевом Nano, ARM64 native binding, частота управления, настоящий geometry checker,
stop/watchdog и работа с физическим Go1 ещё не проверены. Флаги аппаратной готовности
оставлены false; эти результаты не подтверждают полное выполнение safety-пункта ТЗ.
