#!/usr/bin/env bash
# Simulated DOFBOT (Gazebo Harmonic). Runs on ROS_DOMAIN_ID 43 so it can never mix with the real arm (42).
#   ./sim.sh                                   Gazebo window + RViz
#   ./sim.sh headless                          physics only, no windows
#   ./sim.sh "cd tools && python3 goto.py 90 123 5 -2 90 30"   any command, on the sim's ROS graph
cd "$(dirname "$0")"
export SIM=1 ROS_DOMAIN_ID=43
case "${1:-}" in
  "")       export CONTAINER_NAME=dofbot-sim; exec ./ros-laptop.sh "ros2 launch dofbot_sim sim.launch.py" ;;
  headless) export CONTAINER_NAME=dofbot-sim; exec ./ros-laptop.sh "ros2 launch dofbot_sim sim.launch.py headless:=true rviz:=false" ;;
  *)        exec ./ros-laptop.sh "$1" ;;
esac
