#!/usr/bin/env bash
# Source this file in bash; Jetson base builds Humble from source.
: "${ROS_DISTRO:=humble}"
: "${ROS_SETUP_FILE:=/opt/ros/humble/install/setup.bash}"
[[ -f "$ROS_SETUP_FILE" ]] || { echo "Missing ROS setup: $ROS_SETUP_FILE" >&2; return 2; }
source "$ROS_SETUP_FILE"
# Upstream Jetson base may install CycloneDDS as a separate overlay.
if [[ -f /opt/cyclonedds_ws/install/setup.bash ]]; then
    source /opt/cyclonedds_ws/install/setup.bash
fi
# Head image: expose only SDK runtime files, not its temporary build-tool venv.
if [[ -d /opt/go1-sdk/python ]]; then
    export PYTHONPATH="/opt/go1-sdk/python${PYTHONPATH:+:$PYTHONPATH}"
fi

# RealSense SDK and ROS 2 overlay.
if [[ -d /opt/librealsense/lib ]]; then
    export LD_LIBRARY_PATH="/opt/librealsense/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export CMAKE_PREFIX_PATH="/opt/librealsense${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
    export PATH="/opt/librealsense/bin:$PATH"
fi

if [[ -f /opt/realsense_ws/install/local_setup.bash ]]; then
    source /opt/realsense_ws/install/local_setup.bash
fi
