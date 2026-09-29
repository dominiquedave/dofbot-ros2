#!/usr/bin/env bash
# Start the DOFBOT USB camera on the Pi (plan Phase 3): /image_raw + /image_raw/compressed.
#   ./run-camera.sh           foreground
#   ./run-camera.sh --detach  background
#   ./run-camera.sh --stop    stop it
# Stops YahboomArm first: it holds /dev/video0 open. Settings: src/dofbot_camera/config/camera.yaml
set -euo pipefail
cd "$(dirname "$0")"
DETACH=false
for arg in "$@"; do
  case "$arg" in
    --detach) DETACH=true ;;
    --stop) docker stop -t 5 camera >/dev/null 2>&1 && echo "camera stopped" || echo "camera was not running"; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 2 ;;
  esac
done
# By id, not /dev/video0: a replug (the cable tugged as the wrist moved, 2026-09-29) can come back as
# /dev/video1. Inside the container it is always /dev/video0, which camera.yaml expects.
CAM=/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB_2.0_Camera-video-index0
[ -e "$CAM" ] || { echo "no camera at $CAM: is it plugged in?" >&2; exit 1; }
./stop-yahboom.sh || { echo "REFUSING: YahboomArm still holds the camera." >&2; exit 1; }
MODE=-i; [ -t 0 ] && MODE=-it; [ "$DETACH" = true ] && MODE=-d
exec docker run $MODE --rm --init --name camera --network host --ipc host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp \
  --group-add "$(getent group video | cut -d: -f3)" \
  -e ROS_DOMAIN_ID=42 --device "$(readlink -f "$CAM")":/dev/video0 \
  -v "$HOME/dofbot_ws":/ws -w /ws dofbot-ros:pi \
  bash -c ". install/setup.bash && exec ros2 launch dofbot_camera camera.launch.py"
