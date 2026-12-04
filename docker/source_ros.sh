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
