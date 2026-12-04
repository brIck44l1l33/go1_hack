# Источники технических решений

- Главное основание: `requirements/onsite_spec.docx`, переданный документ очного этапа.
- ROS 2 ament_python launch installation:
  https://github.com/ros2/ros2_documentation/blob/rolling/source/Developer-Tools/Launch/Launch-system.rst
- rosbag2 QoS overrides:
  https://github.com/ros2/ros2_documentation/blob/rolling/source/Developer-Tools/Debugging/Testing/Overriding-QoS-Policies-For-Recording-And-Playback.rst
- rosbag2 README: https://github.com/ros2/rosbag2
- Nav2 velocity smoother / TwistStamped:
  https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_velocity_smoother/

Проверить синтаксис и доступность параметров именно в версии организаторов.
Rolling не используется как подразумеваемый target runtime.


Новые источники организаторов сохранены в `docs/organizer/` (пароли исключены).
Дополнительно 04.12.2026 прочитаны текущие upstream-файлы:
- https://raw.githubusercontent.com/cyberbanana777/ros2-base-docker-images/main/ros2-base-humble-jetson/Dockerfile
- https://raw.githubusercontent.com/cyberbanana777/ros2-base-docker-images/main/ros2-base-humble-jetson/ros_entrypoint.sh
- https://raw.githubusercontent.com/cyberbanana777/unitree-go1-hackathon-images/main/extra-humble-jetson-camera/Dockerfile
- https://raw.githubusercontent.com/cyberbanana777/free-dog-sdk/main/README.md

Чтение этих файлов не подтверждает содержимое тегов Registry, hardware API или
наличие обязательной защиты в предоставляемом на площадке SDK.
- https://raw.githubusercontent.com/cyberbanana777/unitree-go1-hackathon-images/main/extra-humble-jetson-camera/docker-compose.yml
- https://raw.githubusercontent.com/cyberbanana777/unitree-go1-hackathon-images/main/extra-humble-jetson-camera/ros2_custom_config_setup/setup.sh


Актуальная замена FreeDog (04.12.2026), просмотрен commit `b91bb9d87c0e7d1e00c0c14c43b301fe324ca619`:
- https://github.com/Urika000/free-dog-unitree-safety/blob/b91bb9d87c0e7d1e00c0c14c43b301fe324ca619/ucl/go1.py
- https://github.com/Urika000/free-dog-unitree-safety/blob/b91bb9d87c0e7d1e00c0c14c43b301fe324ca619/ucl/unitree_safety.py
- https://github.com/Urika000/free-dog-unitree-safety/blob/b91bb9d87c0e7d1e00c0c14c43b301fe324ca619/pyproject.toml
- https://github.com/Urika000/free-dog-unitree-safety/blob/b91bb9d87c0e7d1e00c0c14c43b301fe324ca619/docs/native-wheels-ru.md

Предыдущее замечание о неподтверждённой защите по README старого fork больше не
относится к актуальной зависимости. Ограничения нового API/геометрии/ABI отражены в freedog_sdk.md.
