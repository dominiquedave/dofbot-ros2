#!/usr/bin/env bash
# Simulated DOFBOT (Gazebo Harmonic). Runs on ROS_DOMAIN_ID 43 so it can never mix with the real arm (42).
#   ./sim.sh                                   Gazebo window + RViz
#   ./sim.sh headless                          physics only, no windows
#   ./sim.sh torque                            torque lab: shoulder on raw torque (labs/pid), no sim_driver
#   ./sim.sh drone                             drone altitude lab (labs/drone): X3 quadcopter, Gazebo window
#   ./sim.sh drone-headless                    ... physics only
#   ./sim.sh drone 0.2                         ... with a 0.2 kg payload bolted on (also drone-headless 0.2; -0.15 strips mass off)
#   ./sim.sh view                              reset the Gazebo camera onto the arm (lost it zooming?)
#   ./sim.sh "cd tools && python3 goto.py 90 123 5 -2 90 30"   any command, on the sim's ROS graph
cd "$(dirname "$0")"
export SIM=1 ROS_DOMAIN_ID=43
case "${1:-}" in
  "")       export CONTAINER_NAME=dofbot-sim; exec ./ros-laptop.sh "ros2 launch dofbot_sim sim.launch.py" ;;
  headless) export CONTAINER_NAME=dofbot-sim; exec ./ros-laptop.sh "ros2 launch dofbot_sim sim.launch.py headless:=true rviz:=false" ;;
  torque)   export CONTAINER_NAME=dofbot-sim; exec ./ros-laptop.sh "ros2 launch dofbot_sim sim.launch.py lab:=torque rviz:=false" ;;
  drone|drone-headless)
            export CONTAINER_NAME=dofbot-sim
            gui=""; [ "$1" = drone-headless ] && gui="-s"
            models=/ws/labs/drone/models; prep=true
            [ -n "${2:-}" ] && models=/tmp/drone_models && prep="python3 labs/drone/add_payload.py $2 $models"
            exec ./ros-laptop.sh "$prep || exit 1; export GZ_SIM_RESOURCE_PATH=$models GZ_PARTITION=drone_lab; gz sim -r $gui labs/drone/world.sdf" ;;
  view)     exec ./ros-laptop.sh "gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 --req 'pose: {position: {x: 0.6, y: 0.6, z: 0.45}, orientation: {x: 0.15622985705189124 y: 0.06471252563850328 z: -0.9105743365364627 w: 0.3771722397422858}}'" ;;
  *)        exec ./ros-laptop.sh "$1" ;;
esac
