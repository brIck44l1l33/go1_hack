# go1_navigation

Пакет-заготовка для SLAM, AMCL, robot_localization и Nav2 bringup.
Реализация/configs после реальных TF, lidar и footprint.
Сохранённая карта версионируется; крупные данные — по ссылкам и хешам.
Конечный выход Nav2 remap в /control/nav_cmd_vel; только Twist на границе.
Сейчас пакет устанавливает README, не запускает навигацию.
