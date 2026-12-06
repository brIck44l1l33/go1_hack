#!/usr/bin/env bash
set -eo pipefail
export ROS_LOCALHOST_ONLY=1
# на loopback без multicast Cyclone по умолчанию допускает ~10 участников, а узлов больше
export CYCLONEDDS_URI="<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>"
python3 /checks/mapping.py --domain "$ROS_DOMAIN_ID" --output /out/testmap
field navigation map:=/out/testmap/map.yaml laser_mount:=0,0,0,0,0,0 use_lidar:=false rviz:=false gait:=stock mission:=false cmd_vel_topic:=/go1_field/nav_velocity >/out/nav.log 2>&1 &
launcher=$!
trap 'kill -INT "$launcher" 2>/dev/null || true' EXIT
ros2 run go1_field_navigation navigation_velocity_gate >/out/gate.log 2>&1 &
gate=$!
trap 'kill -INT "$launcher" "$gate" 2>/dev/null || true' EXIT
python3 /checks/navigation.py
kill -INT "$launcher" "$gate" 2>/dev/null || true
wait "$launcher" "$gate" 2>/dev/null || true
trap - EXIT
# Задание 2 на RL-походке: Nav2 (RPP) -> /cmd_vel, mission_runner, точки обследования.
python3 /checks/task2_mission.py --map /out/testmap/map.yaml --domain "$ROS_DOMAIN_ID" --log /out/task2.log
