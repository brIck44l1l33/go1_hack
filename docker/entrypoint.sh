#!/usr/bin/env bash
set -euo pipefail
# Do not replace the organiser's UID/GID and gosu initialization.
base_entrypoint=/ros2_custom_entrypoint.sh
[[ -x "$base_entrypoint" ]] || { echo 'Missing organiser Jetson entrypoint' >&2; exit 2; }
exec "$base_entrypoint" /opt/go1/overlay_entrypoint.sh "$@"
