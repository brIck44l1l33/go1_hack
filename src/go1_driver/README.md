# go1_driver

SDK: [Urika000/free-dog-unitree-safety](https://github.com/Urika000/free-dog-unitree-safety),
полный commit — `config/freedog_sdk.lock.json`. Python/native SDK ставится при сборке
head image из закреплённых исходников для того же CPython 3.10, что и rclpy.

Реализован ROS-независимый low-level адаптер `protected_low_level.py`:

- `JointTargets` фиксирует порядок FR/FL/RR/RL hip/thigh/calf, проверяет 12 конечных
  значений и неотрицательные kp/kd;
- `LowLevelSession.connect()` создаёт клиента без стартового пакета;
- `read_state()` → `Go1Client.read_telemetry()`;
- `send_targets(..., command_at=...)` → только `Go1Client.send_safe()`;
- активный режим требует collision.available и collision.check_path;
- `Rejected`, I/O ошибка и POWER_TRIPPED блокируют дальнейшую активную отправку;
- `request_telemetry(allow_mode_change=True)` — только явный разрешённый запрос;
- `close()`/`block_motion()` не объявляются физическим stop.

Полный backend-контракт — `backend.py`. ROS executables, stock backend, scheduler,
реальный геометрический checker, independent watchdog и stop ещё не реализованы.
Доступ к физическому роботу аппаратными launch остаётся заблокирован.
Подробности API, ABI и остаточных задач — [docs/freedog_sdk.md](../../docs/freedog_sdk.md).
