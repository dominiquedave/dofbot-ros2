# Yahboom vendor material (reference copy, read-only)

Copied 2026-09-26 from the Pi so the course can be read on the laptop. The originals are untouched.

- `container/Dofbot/`: the main English course (chapters 0-9, about 60 notebooks). From `/root/Dofbot` in the Pi's `dofbot` container.
- `container/dofbot_ws/src/`: ROS1 games, the IK server, MoveIt config, MediaPipe, the garbage-sorting YOLO. From `/root/dofbot_ws/src`.
- `container/catkin_ws/src/`: older Python 2 copies used by the phone-app server. From `/root/catkin_ws/src`.
- `host/Yahboom_Project/`: Chinese OpenCV and camera notebooks. From `/home/pi/Yahboom_Project`.

Left out: `yahboomcar_description` (a different, wheeled robot), a duplicate model zip, notebook checkpoints.
Map of what's here: `../docs/YAHBOOM-COURSE-INVENTORY.md`. Plan for porting it: `../docs/ROS2-CURRICULUM.md`.

Don't run these notebooks on the laptop against the real arm. Their hardware code is ROS1/`Arm_Lib` and
talks to I2C directly. Read them, then build the ROS 2 version in `../src/`.
