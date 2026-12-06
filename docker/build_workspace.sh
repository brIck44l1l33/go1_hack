#!/usr/bin/env bash
set -eo pipefail

source /opt/go1/source_ros.sh

command -v colcon

case "${1:?Set head or camera}" in
  head)
    python3 -c 'import rclpy, robot_interface; from ucl.go1 import Go1Client'

    export MAKEFLAGS="-j${BUILD_JOBS:-4}"
    export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS:-4}"

    colcon build --merge-install \
      --executor sequential \
      --cmake-args \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_TESTING=OFF \
      -DONNXRUNTIME_ROOT=/opt/onnxruntime

    rm -rf build log
    ;;

  vision)
    python3 -c 'import rclpy, launch, launch_ros'

    export MAKEFLAGS="-j${BUILD_JOBS:-4}"
    export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS:-4}"

    colcon build --merge-install \
      --executor sequential \
      --packages-select go1_interfaces go1_perception go1_aruco_detector \
      --cmake-args \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_TESTING=OFF
    ;;

  camera)
    python3 -c 'import launch, launch_ros'

    test -d /opt/UnitreecameraSDK/include
    test -d /opt/UnitreecameraSDK/lib
    test "$(/opt/opencv-4.1.1/bin/opencv_version)" = '4.1.1'

    link_args=()

    # Temporary DRM workaround for building without Jetson runtime.
    if [[ ! -s /usr/lib/aarch64-linux-gnu/libdrm.so.2 ]]; then
      echo "Using temporary libdrm fallback for build"

      test -s /usr/lib/aarch64-linux-gnu/libdrm.so.2.4.0

      drm_fix=$(mktemp -d)
      trap 'rm -rf -- "$drm_fix"' EXIT

      ln -s /usr/lib/aarch64-linux-gnu/libdrm.so.2.4.0 \
        "$drm_fix/libdrm.so.2"

      ln -s libdrm.so.2 "$drm_fix/libdrm.so"

      export LD_LIBRARY_PATH="$drm_fix${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

      link_args+=("-DCMAKE_EXE_LINKER_FLAGS=-Wl,-rpath-link,$drm_fix")
    fi

    colcon build --packages-select go1_cameras \
      --merge-install --cmake-args \
      -DCMAKE_BUILD_TYPE=Release \
      -DGO1_CAMERA_CHECK_OPENCV=ON \
      -DOpenCV_DIR=/opt/opencv-4.1.1/lib/cmake/opencv4 \
      "${link_args[@]}"
    ;;

  *)
    echo 'Unknown image role' >&2
    exit 2
    ;;
esac
