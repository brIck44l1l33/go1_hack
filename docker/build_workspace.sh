#!/usr/bin/env bash
set -eo pipefail
source /opt/go1/source_ros.sh
command -v colcon
# Python bindings must match the source-built ROS installation.
case "${1:?Set head or camera}" in
  head)
    python3 -c 'import dataclasses, rclpy, robot_interface; from ucl.go1 import Go1Client'
    colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
    ;;
  camera)
    python3 -c 'import launch, launch_ros'
    test -d /opt/UnitreecameraSDK/include
    test -d /opt/UnitreecameraSDK/lib
    test "$(/opt/opencv-4.1.1/bin/opencv_version)" = '4.1.1'
    colcon build --packages-select go1_cameras --merge-install --cmake-args \
      -DCMAKE_BUILD_TYPE=Release -DGO1_CAMERA_CHECK_OPENCV=ON \
      -DOpenCV_DIR=/opt/opencv-4.1.1/lib/cmake/opencv4
    ;;
  *) echo 'Unknown image role' >&2; exit 2 ;;
esac
