# Yahboom course → ROS 2 on the split architecture

Goal: learn from Yahboom's DOFBOT course, but build every exercise as a **ROS 2 package in Docker**
on the laptop+Pi split, not as loose scripts or vendor notebooks. The vendor material is the textbook;
`src/` is where the work lives.

- Textbook: `yahboom/` (read-only copy of the Pi's vendor files); map in `YAHBOOM-COURSE-INVENTORY.md`
- Architecture and phases: `~/Documents/DOFBOT-SPLIT-ARCHITECTURE.md`
- Results: `LAB-NOTES.md`

## Rules of the road

1. **The Pi does I/O only**: servos (`dofbot_hw`, done) and camera capture. Everything that thinks runs
   on the laptop: perception on the RTX 3070 Ti, kinematics, planning, simulation, training.
2. **Simulation first**: each motion lesson runs in RViz/Gazebo before the real arm, and on the real arm
   in dry run before `--live`.
3. **One interface to the arm**: `/joint_commands` → `dofbot_hw` (safety filter on the Pi). No lesson
   talks to I2C, and nothing uses `Arm_Lib`.
4. **Vendor code is read, not run**: it is ROS1/Python 2, calls a closed-source aarch64 IK library, and
   some of it has hardcoded cloud keys. Reproduce the idea, don't port the file.

## Packages (`src/`)

| Package | Runs on | Status | Replaces (Yahboom) |
|---|---|---|---|
| `dofbot_hw` | Pi | ✅ Phase 2 | `Arm_Lib`, `YahboomArm.pyc` servo I/O |
| `dofbot_description` | laptop | ✅ (no gripper yet) | `dofbot_info/urdf` |
| `dofbot_camera` | Pi | ✅ Phase 3 | the `cv2.VideoCapture` in every notebook |
| `dofbot_perception` | laptop (GPU) | ✅ YOLO (Phase 3), color (unit 6); calibration next | HSV color ID, the perspective/"calibration square" trick, YOLOv4-tiny garbage sorting |
| `dofbot_kinematics` | laptop | ✅ FK/IK + tests (unit 3); drive the arm with it in Phase 4 | `libdofbot_kinemarics.so` (closed, aarch64-only, z forced to 0.01, roll = f(reach)) |
| `dofbot_moveit_config` | laptop | Phase 5 | `dofbot_config` (MoveIt 1) |
| `dofbot_gazebo` | laptop | Phase 5-6 | nothing (Yahboom has no simulation) |
| `dofbot_apps` | laptop | ✅ color_follower (unit 6); pick-and-place Phase 4+ | the game demos: sorting, stacking, following, snake, gestures |
| `dofbot_bringup` | both | as needed | `YahboomArm.pyc` start-up, and today's `arm.sh` |

## Units: lesson → ROS 2 exercise

| # | Yahboom material (`yahboom/…`) | Build in ROS 2 | Where | Laptop advantage | Phase |
|---|---|---|---|---|---|
| 1 | `container/Dofbot/3.ctrl_Arm` 3-5, 8-11; `Arm_Lib.py` | **Done**: `dofbot_hw`. Then redo 9-11 (blind pick/place from fixed poses) as a `dofbot_apps` node that sends `/joint_commands` | Pi + laptop | safe replay in RViz first | 2 ✅ |
| 2 | `dofbot_ws/src/dofbot_info/urdf` | Add the gripper to the URDF; check FK against the real arm with calipers (TODO sec. 22) | laptop | RViz, TF | 2-4 |
| 3 | `dofbot_info/src/dofbot_server.cpp`, `dofbot_moveit/src/*kinematics*` (course ch.5 is **empty**) | `dofbot_kinematics`: closed-form 5-DOF IK + FK as a service/library, cross-checked against KDL LMA. Unit tests with no arm | laptop | none needed, but it runs on x86 (the vendor .so can't) | 4 |
| 4 | `dofbot_config`, `dofbot_moveit/scripts/01-04`, `src/02-06` | `dofbot_moveit_config` (MoveIt 2): fake controllers, then Gazebo, then the real arm via `dofbot_hw` | laptop | planning plus collision checking in sim | 5 |
| 5 | `Dofbot/4.opencv` ch.1-4 (esp. `2.Transform/07_perspectivity`) | Work through them as small `dofbot_perception` nodes on `/image_raw/compressed`, results in `rqt_image_view` | laptop | full-rate on the i7/GPU instead of the Pi | 3 |
| 6 | `6.AI_Visual/5.Color recognition`, `dofbot_color_follow/HSV_calibration`, the Pi's `color_hsv.txt` | Color detection node with HSV as ROS parameters (live-tuned with `rqt_reconfigure`). **Port your ROS1 `dofbot-tracker` here** as the first closed-loop app | laptop | faster loop, no `YahboomArm` I2C contention | 3-4 |
| 7 | `dofbot_config.py`, `identify_target.py` (hand-tuned `x=(px-320)/4000` mapping) | Proper camera calibration (`camera_calibration` package) + ArUco/homography table frame published in TF | laptop | calibration GUI, TF | 4 |
| 8 | `dofbot_color_identify` → `dofbot_color_stacking` → `dofbot_snake_follow` | `dofbot_apps` pick-and-place: see → IK → move (TODO sec. 12). Gazebo first | laptop | sim, planning | 4-5 |
| 9 | `6.AI_Visual/8.Object recognition`, `yolov5-USB`, `dofbot_garbage_yolov4_tiny` (16 classes) | YOLO node on CUDA (Ultralytics in the laptop image). **Retrain** on your own objects on the GPU; plug into unit 8 | laptop GPU | 30+ fps inference and training (impossible on the Pi) | 3, 6 |
| 10 | `dofbot_mediapipe`, `arm_mediapipe`; voice ch.7-9 (optional) | MediaPipe hand/pose → arm teleop node. Skip voice (needs an I2C module that isn't fitted) and the Baidu-API gesture demos | laptop | MediaPipe at full rate | 6 |

## What the vendor course gets wrong (and the rebuild fixes)

- **IK is a black box and a special case**: z is fixed at 0.01 m and the grasp roll comes from a linear
  function of reach. Two IK servers with different URDFs disagree (`arm_info` vs `dofbot_info`).
  Unit 3 replaces both with one tested, readable solver.
- **Camera-to-table is a magic formula** tied to Yahboom's printed mat. Unit 7 replaces it with calibration.
- **Everything shares one I2C bus with no owner**, which is why your OLED daemon and `YahboomArm` could
  corrupt reads. `dofbot_hw` is now the only owner.
- **No simulation anywhere.** Units 4, 8 and 9 add it.

## Next concrete steps

1. ~~**Phase 3**~~ done 2026-09-29: camera 16 fps, YOLO on GPU, ~30 ms capture -> detection (LAB-NOTES).
   Fix first: cable slack across the wrist (the camera dropped off USB when the arm moved).
2. ~~**Unit 6**~~ done 2026-09-30: color_detector + color_follower, live-tested (LAB-NOTES).
3. ~~**Unit 3**~~ done 2026-09-30: dofbot_kinematics, 26 tests.
4. **Next: unit 7** (camera calibration + table frame in TF), then **unit 8** pick-and-place with the new IK (Phase 4).
