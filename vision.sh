#!/usr/bin/env bash
# One-click DOFBOT vision session (the "DOFBOT Vision" app launcher, plan Phase 3):
# wait for the Pi, start its camera, run YOLO on this laptop's GPU and show the boxes in
# rqt_image_view. Closing the window stops the detector, and the camera if this session started it.
# The arm itself is not touched. Log: ~/.cache/dofbot-vision.log
set -uo pipefail
WS="$(dirname "$(readlink -f "$0")")"
PI=pi@raspberrypi.local
ICON="$HOME/.local/share/icons/dofbot-rviz.png"
LOG="$HOME/.cache/dofbot-vision.log"
BOOT_WAIT_S=180
ssh_pi() { ssh -o BatchMode=yes -o ConnectTimeout=4 "$PI" "$@"; }
note() { echo "$1"; notify-send -a DOFBOT -i "$ICON" "DOFBOT" "$1"; }
fail() { echo "FAILED: $1"; notify-send -u critical -a DOFBOT -i "$ICON" "DOFBOT: can't start vision" "$1"; exit 1; }

exec >>"$LOG" 2>&1
echo "=== $(date '+%F %T') vision.sh $*"

waited=0
until ssh_pi 'docker info >/dev/null 2>&1'; do
  [ "$waited" -eq 0 ] && note "Waiting for the arm to come online (switch it on if it's off)…"
  [ "$waited" -ge "$BOOT_WAIT_S" ] && fail "raspberrypi.local didn't answer within ${BOOT_WAIT_S} s."
  sleep 5; waited=$((waited + 5))
done

STARTED=false
if [ "$(ssh_pi "docker inspect -f '{{.State.Running}}' camera 2>/dev/null")" = true ]; then
  echo "reusing the running camera"
else
  out=$(ssh_pi '~/dofbot_ws/run-camera.sh --detach' 2>&1) || fail "the camera didn't start: ${out##*$'\n'}"
  echo "$out"
  STARTED=true
fi
cleanup() {
  if [ "$STARTED" = true ]; then
    ssh_pi '~/dofbot_ws/run-camera.sh --stop' && note "Vision closed: camera stopped."
  fi
}
trap cleanup EXIT

note "Camera up. Starting YOLO on the GPU…"
# One container: the detector in the background, the viewer in front. Closing the viewer ends
# the container, and --init takes the detector down with it.
"$WS/ros-laptop.sh" "ros2 run dofbot_perception yolo_detector --ros-args \
  --params-file src/dofbot_perception/config/yolo.yaml & \
  exec ros2 run rqt_image_view rqt_image_view /detections/image/compressed"
