#!/usr/bin/env bash
# One-click DOFBOT session (the "DOFBOT Arm" app launcher):
# wait for the arm's Pi, start the arm driver there over SSH, open RViz on the live arm,
# and stop the driver again when the RViz window closes.
#   arm.sh           live VIEW: driver in dry run, reads the real arm and never moves it
#   arm.sh --live    servos enabled (asks for confirmation first)
#   arm.sh --gui     no Pi: joint sliders drive the model locally
#   arm.sh --ghost   live view plus the IK ghost arm (never moves the arm)
# Log: ~/.cache/dofbot-arm.log
set -uo pipefail
WS="$(dirname "$(readlink -f "$0")")"
PI=pi@raspberrypi.local
ICON="$HOME/.local/share/icons/dofbot-rviz.png"
LOG="$HOME/.cache/dofbot-arm.log"
BOOT_WAIT_S=180
ssh_pi() { ssh -o BatchMode=yes -o ConnectTimeout=4 "$PI" "$@"; }
note() { echo "$1"; notify-send -a DOFBOT -i "$ICON" "DOFBOT" "$1"; }
fail() { echo "FAILED: $1"; notify-send -u critical -a DOFBOT -i "$ICON" "DOFBOT: can't start" "$1"; exit 1; }

exec >>"$LOG" 2>&1
echo "=== $(date '+%F %T') arm.sh $*"

MODE=view; GHOST=
case "${1:-}" in
  --live) MODE=live ;;
  --gui) exec "$WS/rviz.sh" --gui ;;
  --ghost) GHOST=--ghost ;;
esac
if [ "$MODE" = live ] && ! zenity --question --title="DOFBOT: enable servos?" --width=380 \
    --ok-label="Enable servos" --cancel-label="View only" \
    --text="The arm will move when commanded.\n\nClear its reach and keep the power switch within reach."; then
  MODE=view
fi

# 1. Wait for the Pi (it takes a minute or so to boot after the arm is switched on).
waited=0
until ssh_pi 'docker info >/dev/null 2>&1'; do
  [ "$waited" -eq 0 ] && note "Waiting for the arm to come online (switch it on if it's off)…"
  [ "$waited" -ge "$BOOT_WAIT_S" ] && fail "raspberrypi.local didn't answer within ${BOOT_WAIT_S} s. Is the arm on and on the same Wi-Fi?"
  sleep 5; waited=$((waited + 5))
done

# 2. Start the arm driver, or reuse one that's already running in the right mode.
want_dry=true; [ "$MODE" = live ] && want_dry=false
running=$(ssh_pi "docker inspect -f '{{.State.Running}} {{join .Args \" \"}}' arm_driver 2>/dev/null")
STARTED=false
if [[ "$running" == true* && "$running" == *"dry_run:=$want_dry"* ]]; then
  echo "reusing the running arm_driver"
else
  [[ "$running" == true* ]] && ssh_pi '~/dofbot_ws/run-arm.sh --stop'
  flags=--detach; [ "$MODE" = live ] && flags="--detach --live"
  out=$(ssh_pi "~/dofbot_ws/run-arm.sh $flags" 2>&1) || fail "the arm driver didn't start: ${out##*$'\n'}"
  echo "$out"
  STARTED=true
fi
for _ in $(seq 20); do
  ssh_pi 'docker logs arm_driver 2>&1 | grep -q "arm_driver up"' && break
  sleep 1
done || true
ssh_pi 'docker logs arm_driver 2>&1 | grep -q "arm_driver up"' \
  || fail "the arm driver started but never came up. See: ssh $PI docker logs arm_driver"

# 3. Stop the driver when this session ends (RViz closed), but only if we started it.
cleanup() {
  if [ "$STARTED" = true ]; then
    ssh_pi '~/dofbot_ws/run-arm.sh --stop' && note "Session closed: arm driver stopped."
  fi
}
trap cleanup EXIT

if [ "$MODE" = live ]; then note "SERVOS LIVE. Opening RViz…"; else note "Live view (dry run: the arm won't move). Opening RViz…"; fi
"$WS/rviz.sh" $GHOST
