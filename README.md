# DOFBOT on ROS 2: laptop GPU + Raspberry Pi

A Yahboom DOFBOT 6-DOF arm rebuilt as ROS 2 Jazzy packages in Docker. The Pi 5 on the arm only does
hardware I/O (servos, camera); a laptop with an RTX 3070 Ti does perception, kinematics, planning and simulation.

| Path | What |
|---|---|
| `src/dofbot_hw` | Pi arm driver: sole I2C owner, clamps, step/speed/rate limits, watchdog, e-stop |
| `src/dofbot_description` | URDF + RViz view |
| `arm.sh` | one-click session: wait for the Pi, start the driver over SSH, open RViz ("DOFBOT Arm" launcher) |
| `ros-laptop.sh`, `pi/ros-pi.sh`, `pi/run-arm.sh` | container launchers (laptop, Pi) |
| `docker/` | `dofbot-ros:laptop` and `dofbot-ros:pi` images |
| `tools/` | `jog.py` (nudge a joint), `sweep.py` (streamed move) |
| `src/latency` | laptop <-> Pi round-trip test (`rtt_ping.py` / `rtt_echo.py`) |
| `docs/ROS2-CURRICULUM.md` | the plan: Yahboom's course rebuilt as ROS 2 packages |
| `docs/YAHBOOM-COURSE-INVENTORY.md` | map of the vendor course material |
| `LAB-NOTES.md` | measurements and bugs, phase by phase |

The Pi copies of `pi/*.sh` live at `~/dofbot_ws/` there; `src/dofbot_hw` is rsynced to the Pi.
