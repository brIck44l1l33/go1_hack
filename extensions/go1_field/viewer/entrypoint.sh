#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /opt/viewer/install/setup.bash
: "${ROS_DOMAIN_ID:?Set ROS_DOMAIN_ID (выданный организаторами)}"
exec "$@"
