# Правила проекта

- Сверяй изменения с `docs/requirements/onsite_spec.docx` и матрицей требований.
- Не подменяй требования очного этапа интерфейсами заочного T3–T5.
- Только `go1_driver` обращается к FreeDog SDK. Защита суставов и самоколлизий
  должна проходить через обязательные функции предоставленного форка, без bypass.
- Не угадывай SDK API, порты, joint order, знаки IMU, topic names датчиков,
  параметры питания, размеры робота, калибровки или базовые Docker-образы.
- Изменение контракта отражай в `config/topics.json` и `docs/interfaces.md`.
- Отмечай реализации и заглушки явно. Mock не считается готовым драйвером.
- Перед изменениями командного тракта проверь timeout, NaN, конфликт источников
  и поведение при потере соединения. Выполни `make check test`.
- Не добавляй bag, пароли, логи обучения или большие веса в обычный Git.

- Учитывай `docs/organizer/README.md`: Jetson — Bionic/Humble source build,
  camera SDK — C++/OpenCV 4.1.1 без cv_bridge; generic ARM64 Jammy не эквивалентен.
- Сохраняй entrypoint базы для HOST_UID/HOST_GID и source ROS из install/setup.bash.
- NTP настраивается на хостах; не запускай chronyd и коррекцию часов в контейнерах.
- Не коммить учётные данные из документов и не угадывай left/right по .14/.15.

- Текущий SDK — Urika000/free-dog-unitree-safety, полный SHA в config/freedog_sdk.lock.json.
  Low-level команды только через Go1Client.send_safe с исходным local monotonic command_at.
- Native PositionLimit/PowerProtect не заменяют collision.check_path. Для активного
  адаптера настоящий checker обязателен; заглушка always-True не допускается.
- Проверяй Python/native/rclpy ABI. Head installer использует CPython 3.10/source build;
  Jammy wheel не подставляется в Bionic автоматически. Camera image не изменять ради SDK.
