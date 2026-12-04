# go1_cameras

Пакет переведён в C++/ament_cmake по рекомендациям организаторов. Реализован только
абстрактный контракт `include/go1_cameras/backend.hpp` и блокирующий camera launch;
SDK adapter и executable ещё не реализованы.

База: `registry.lab.home.arpa/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0`.
В проверенном исходнике Dockerfile SDK находится в `/opt/UnitreecameraSDK`, OpenCV —
`/opt/opencv-4.1.1`, CMake config — `/opt/opencv-4.1.1/lib/cmake/opencv4`.
Docker-сборка включает `GO1_CAMERA_CHECK_OPENCV=ON` и EXACT-проверку версии 4.1.1.
Пути и фактическую ревизию SDK дополнительно проверить в скачанном образе по digest.

Штатные камеры не UVC: использовать официальный UnitreeCameraSDK, не V4L2 capture.
Кодировать JPEG напрямую OpenCV 4.1.1 и публиковать `sensor_msgs/msg/CompressedImage`.
`cv_bridge`, обновление OpenCV через apt/pip и зависимости на head-perception здесь
не добавлять: они могут изменить ABI. ArUco-декодирование работает отдельно, на голове.
Две корпусные платы используют один образ с `CAMERA_SIDE=left/right`; соответствие
реальным IP .14/.15 подтверждается на стенде.
