#!/usr/bin/env bash
set -euo pipefail
: "${ROS_DISTRO:?Set ROS_DISTRO}"
: "${TEAM_ROS_DOMAIN_ID:?Set assigned domain}"
: "${ROS_DOMAIN_ID:?Set assigned domain}"
[[ "$ROS_DOMAIN_ID" =~ ^[0-9]+$ ]] || { echo 'ROS_DOMAIN_ID must be numeric' >&2; exit 2; }
[[ "$ROS_DOMAIN_ID" == "$TEAM_ROS_DOMAIN_ID" ]] || { echo 'Team domain mismatch' >&2; exit 2; }
export ROS_LOCALHOST_ONLY=0
set +u
source "/opt/ros/$ROS_DISTRO/setup.bash"
source /opt/go1_ws/install/setup.bash
set -u
exec "$@"
