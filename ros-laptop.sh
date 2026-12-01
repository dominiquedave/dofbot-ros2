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
# Debian names NVIDIA's EGL/GLX front-ends differently, so nvidia-container-toolkit skips them and Gazebo
# (EGL) fell back to Mesa software rendering at 220% CPU (2026-12-01). Mount them explicitly.
NVGL=""
for lib in libEGL_nvidia.so.0 libGLX_nvidia.so.0; do
  real=$(readlink -f "/usr/lib/x86_64-linux-gnu/$lib" 2>/dev/null) && [ -f "$real" ] && NVGL="$NVGL -v $real:/usr/lib/x86_64-linux-gnu/$lib:ro"
done
# ...and make GLVND pick them over Mesa (which otherwise wins and renders on the CPU).
[ -n "$NVGL" ] && NVGL="$NVGL -e __GLX_VENDOR_LIBRARY_NAME=nvidia -e __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
exec docker run $TTY --rm --init ${CONTAINER_NAME:+--name $CONTAINER_NAME} --network host --ipc host --gpus all \
  --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42} ${PI_IP:+-e ROS_STATIC_PEERS=$PI_IP} -e DISPLAY="$DISPLAY" -e NVIDIA_DRIVER_CAPABILITIES=all \
  --device /dev/dri --group-add "$(getent group video | cut -d: -f3)" --group-add "$(getent group render | cut -d: -f3)" \
  -v /tmp/.X11-unix:/tmp/.X11-unix $NVGL -v "$HOME/dofbot_ws":/ws -w /ws \
  dofbot-ros:laptop bash -c '[ -f install/setup.bash ] && . install/setup.bash; '"${1:-exec bash}"
