#!/usr/bin/env bash
# Pi side of the DOFBOT ROS 2 graph: host networking for DDS, I2C for the servo board,
# camera for Phase 3. Runs as pi so build/ install/ log/ stay editable on the host.
#   ./ros-pi.sh                        interactive shell
#   ./ros-pi.sh "colcon build"         run one command (workspace overlay sourced)
TTY=-i; [ -t 0 ] && TTY=-it
exec docker run $TTY --rm --init --network host --ipc host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp \
  --group-add "$(getent group i2c | cut -d: -f3)" --group-add "$(getent group video | cut -d: -f3)" \
  -e ROS_DOMAIN_ID=42 --device /dev/i2c-1 --device /dev/video0 \
  -v "$HOME/dofbot_ws":/ws -w /ws dofbot-ros:pi \
  bash -c "[ -f install/setup.bash ] && . install/setup.bash; ${1:-exec bash}"
