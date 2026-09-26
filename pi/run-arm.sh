#!/usr/bin/env bash
# Start the DOFBOT arm driver on the Pi (plan Phase 2).
#   ./run-arm.sh          dry run: reads the real arm, logs servo writes instead of sending them
#   ./run-arm.sh --live   servos move. Stops Yahboom's YahboomArm first (two I2C writers = arm fights itself)
#   --detach              run in the background (the laptop's DOFBOT launcher uses this over SSH)
#   ./run-arm.sh --stop   stop a running driver
# The fixed container name makes a second driver impossible: docker refuses a duplicate name.
set -euo pipefail
cd "$(dirname "$0")"
DRY=true; DETACH=false
for arg in "$@"; do
  case "$arg" in
    --live) DRY=false ;;
    --detach) DETACH=true ;;
    --stop) docker stop -t 5 arm_driver >/dev/null 2>&1 && echo "arm_driver stopped" || echo "arm_driver was not running"; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 2 ;;
  esac
done
if [ "$DRY" = false ]; then
  # YahboomArm ignores SIGTERM (seen 2026-09-26), so escalate and then VERIFY it is gone.
  for sig in TERM INT KILL; do
    docker exec dofbot pgrep -f YahboomArm.pyc >/dev/null 2>&1 || break
    echo "Stopping YahboomArm with SIG$sig (bash ~/Docker_Ros.sh brings it back)..."
    docker exec dofbot pkill -$sig -f YahboomArm.pyc || true
    sleep 2
  done
  if docker exec dofbot pgrep -f YahboomArm.pyc >/dev/null 2>&1; then
    echo "REFUSING --live: YahboomArm is still running and would fight this driver on I2C." >&2
    exit 1
  fi
fi
# oled_daemon polls servo positions every 3 s; its reads can interleave with ours on I2C.
docker exec dofbot pkill -f "oled_daemon|Arm/oled.py" 2>/dev/null && \
  echo "Paused the OLED daemon (bash ~/Docker_Ros.sh restarts it)." || true
MODE=-i; [ -t 0 ] && MODE=-it; [ "$DETACH" = true ] && MODE=-d
exec docker run $MODE --rm --init --name arm_driver --network host --ipc host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp \
  --group-add "$(getent group i2c | cut -d: -f3)" \
  -e ROS_DOMAIN_ID=42 --device /dev/i2c-1 \
  -v "$HOME/dofbot_ws":/ws -w /ws dofbot-ros:pi \
  bash -c ". install/setup.bash && exec ros2 run dofbot_hw arm_driver --ros-args \
    --params-file src/dofbot_hw/config/arm_driver.yaml -p dry_run:=$DRY"
