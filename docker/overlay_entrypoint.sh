#!/usr/bin/env bash
set -eo pipefail
source /opt/go1/source_ros.sh
source /opt/go1_ws/install/setup.bash
: "${TEAM_ROS_DOMAIN_ID:?Set assigned domain}"
: "${ROS_DOMAIN_ID:?Set assigned domain}"
[[ "$ROS_DOMAIN_ID" =~ ^[0-9]+$ ]] || { echo 'ROS_DOMAIN_ID must be numeric' >&2; exit 2; }
[[ "$ROS_DOMAIN_ID" == "$TEAM_ROS_DOMAIN_ID" ]] || { echo 'Team domain mismatch after sourcing ROS' >&2; exit 2; }
export ROS_LOCALHOST_ONLY=0
exec "$@"
