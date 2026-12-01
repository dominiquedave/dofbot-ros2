#!/usr/bin/env bash
# Laptop side of the DOFBOT ROS 2 graph. Host networking so DDS discovery sees the Pi;
# GPU for Phase 3 perception; runs as you so build/ install/ log/ stay yours.
#   ./ros-laptop.sh                          interactive shell
#   ./ros-laptop.sh "colcon build"           run one command (workspace overlay sourced)
xhost +local:docker >/dev/null 2>&1 || true   # let RViz draw on XWayland
TTY=-i; [ -t 0 ] && TTY=-it
# Unicast discovery to the Pi as well as multicast: the home router stops forwarding DDS's multicast
# group after ~20 min (IGMP snooping), so the laptop silently loses every Pi node (2026-11-17).
[ -n "$SIM" ] || PI_IP=$(getent ahostsv4 raspberrypi.local 2>/dev/null | awk 'NR==1{print $1}')
exec docker run $TTY --rm --init ${CONTAINER_NAME:+--name $CONTAINER_NAME} --network host --ipc host --gpus all \
  --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42} ${PI_IP:+-e ROS_STATIC_PEERS=$PI_IP} -e DISPLAY="$DISPLAY" -e NVIDIA_DRIVER_CAPABILITIES=all \
  --device /dev/dri --group-add "$(getent group video | cut -d: -f3)" --group-add "$(getent group render | cut -d: -f3)" \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v "$HOME/dofbot_ws":/ws -w /ws \
  dofbot-ros:laptop bash -c '[ -f install/setup.bash ] && . install/setup.bash; '"${1:-exec bash}"
