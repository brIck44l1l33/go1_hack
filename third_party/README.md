# Внешние зависимости

| Зависимость | Адрес | Статус |
| --- | --- | --- |
| Актуальный protected FreeDog | https://github.com/Urika000/free-dog-unitree-safety | `b91bb9d87c0e7d1e00c0c14c43b301fe324ca619`; Python/native binding из исходников |
| Native Unitree SDK | https://github.com/unitreerobotics/unitree_legged_sdk | `4539a6c10dfbc9781cea6fcb7d51bc6ddc6f71e1`, только binding Safety |
| Официальный camera SDK | https://github.com/unitreerobotics/UnitreecameraSDK | В vendor camera image; извлечь commit из скачанной базы |
| Lidar ROS 2 driver | https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2 | Кандидат; точная модель лидара неизвестна |
| Gait reference | https://github.com/Improbable-AI/walk-these-ways | Отправная точка; не доказательство собственного обучения |
| Базы ROS 2 | https://github.com/cyberbanana777/ros2-base-docker-images | Проверены исходники Jetson Dockerfile/entrypoint |
| Camera image | https://github.com/cyberbanana777/unitree-go1-hackathon-images | Проверен исходник camera Dockerfile |

FreeDog lock — `config/freedog_sdk.lock.json`; native SDK не используется как обходной
raw low-level транспорт. Python пакет без robot_interface недостаточен. Head installer
собирает оба компонента для ROS/CPython 3.10 и сохраняет provenance/лицензии в образе.
Старый cyberbanana777/free-dog-sdk не является текущей зависимостью; ссылка сохранена
только в историческом документе. Основной guide — [docs/freedog_sdk.md](../docs/freedog_sdk.md).

В активном low-level режиме обязательны send_safe и настоящий collision.check_path.
Нельзя подключать фиктивный checker, автоматически сбрасывать power latch или отправлять
непроверенные lowCmd в обход SDK. Нативные функции не заменяют проверенный stop/watchdog.

Camera SDK/OpenCV остаются изолированы в camera image с ABI 4.1.1. Digests Registry
и фактические ревизии сверяются на целевых образах. Лицензия корневого проекта пока
не выбрана; лицензии зависимостей сохраняются при сборке и публикации.
