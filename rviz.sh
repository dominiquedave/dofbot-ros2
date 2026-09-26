#!/usr/bin/env bash
# Open the DOFBOT RViz view (used by the "DOFBOT RViz" app launcher).
#   rviz.sh          follow the real arm (needs run-arm.sh on the Pi)
#   rviz.sh --gui    no Pi: joint sliders drive the model locally
# Output goes to ~/.cache/dofbot-rviz.log, since a launcher has no terminal.
GUI=false; [ "${1:-}" = "--gui" ] && GUI=true
exec "$(dirname "$(readlink -f "$0")")/ros-laptop.sh" \
  "exec ros2 launch dofbot_description display.launch.py gui:=$GUI" > "$HOME/.cache/dofbot-rviz.log" 2>&1
