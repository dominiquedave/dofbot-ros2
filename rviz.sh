#!/usr/bin/env bash
# Open the DOFBOT RViz view (used by the "DOFBOT RViz" app launcher).
#   rviz.sh          follow the real arm (needs run-arm.sh on the Pi)
#   rviz.sh --gui    no Pi: joint sliders drive the model locally
#   rviz.sh --ghost  add the IK ghost arm (drag a target, see the solution); combine with --gui
# Output goes to ~/.cache/dofbot-rviz.log, since a launcher has no terminal.
GUI=false; LAUNCH="dofbot_description display.launch.py"
for arg in "$@"; do
  case "$arg" in
    --gui) GUI=true ;;
    --ghost) LAUNCH="dofbot_kinematics ghost.launch.py" ;;
  esac
done
exec "$(dirname "$(readlink -f "$0")")/ros-laptop.sh" \
  "exec ros2 launch $LAUNCH gui:=$GUI" > "$HOME/.cache/dofbot-rviz.log" 2>&1
