#!/usr/bin/env bash
# Stop Yahboom's YahboomArm.pyc (in the `dofbot` container). It owns the servo I2C bus AND keeps
# the USB camera open (/dev/video0 "Device or resource busy", seen 2026-09-29), so our driver and
# camera node can't coexist with it. `bash ~/Docker_Ros.sh` brings it back.
# It ignores SIGTERM and SIGINT (seen 2026-09-26), so escalate, then VERIFY it is gone.
set -uo pipefail
for sig in TERM INT KILL; do
  docker exec dofbot pgrep -f YahboomArm.pyc >/dev/null 2>&1 || break
  echo "Stopping YahboomArm with SIG$sig (bash ~/Docker_Ros.sh brings it back)..."
  docker exec dofbot pkill -$sig -f YahboomArm.pyc || true
  sleep 2
done
if docker exec dofbot pgrep -f YahboomArm.pyc >/dev/null 2>&1; then
  echo "YahboomArm is still running." >&2
  exit 1
fi
