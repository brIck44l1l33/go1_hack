# Внешние зависимости

| Зависимость | Адрес | Статус |
| --- | --- | --- |
| FreeDog Python fork | https://github.com/cyberbanana777/free-dog-sdk | URL известен; safety commit/API требуют подтверждения |
| Официальный camera SDK | https://github.com/unitreerobotics/UnitreecameraSDK | В vendor camera image; извлечь commit из скачанной базы |
| Official legged SDK | https://github.com/unitreerobotics/unitree_legged_sdk | Справочный; не заменяет обязательный форк из ТЗ |
| Lidar ROS 2 driver | https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2 | Кандидат; точная модель лидара неизвестна |
| Gait reference | https://github.com/Improbable-AI/walk-these-ways | Допустимая отправная точка; не доказательство собственного обучения |
| Базы ROS 2 | https://github.com/cyberbanana777/ros2-base-docker-images | Проверены исходники Jetson Dockerfile/entrypoint |
| Camera image | https://github.com/cyberbanana777/unitree-go1-hackathon-images | Проверен исходник camera Dockerfile |

Не переносить публичные примеры SDK с отключённой защитой/перенастройкой сети в
автоматический запуск. ТЗ требует функции защиты суставов и самоколлизий именно
форка организаторов. В просмотренном README FreeDog указано отсутствие safety;
сам по себе URL не подтверждает готовность. После согласования закрепить commit.
Camera SDK и OpenCV уже собраны в специальной базе; сохранять ABI 4.1.1.
Ревизии в Registry-образе могут отличаться от текущего main репозитория: фиксировать
фактический digest базы и commit SDK, не выдавать сетевую проверку за запуск образа.
Лицензии проверить перед публикацией. Лицензия корневого проекта пока не выбрана.
