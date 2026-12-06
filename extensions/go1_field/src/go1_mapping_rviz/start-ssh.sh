#!/usr/bin/env bash
set -eo pipefail
: "${DISPLAY:?Connect from WSL using ssh -Y}"
ttydev=${1:-/dev/ttyUSB0}
[[ -c "$ttydev" ]] || { echo "Missing D500 device: $ttydev"; exit 1; }
image=go1-field:rviz-arm64
docker image inspect "$image" >/dev/null
auth=$(mktemp)
trap 'rm -f "$auth"' EXIT
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge -
[[ -s "$auth" ]] || { echo "No SSH X11 cookie for $DISPLAY"; exit 1; }
mkdir -p "$HOME/go1-field-maps"
docker run --rm -it --init --name go1-map-rviz --network host --runtime=runc \
  --device "$ttydev:$ttydev:r" -v "$HOME/go1-field-maps:/maps" \
  -v "$auth:/tmp/field.xauth:ro" -e XAUTHORITY=/tmp/field.xauth -e DISPLAY \
  -e ROS_DOMAIN_ID=73 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  "$image" ros2 launch go1_mapping_rviz mapping_view.launch.py use_lidar:=true
