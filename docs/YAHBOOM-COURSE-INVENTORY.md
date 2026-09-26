# Yahboom DOFBOT course material: inventory

Surveyed 2026-09-26, read-only, over SSH to `pi@raspberrypi.local` (Pi 5, Debian 12 Bookworm, aarch64,
vendor SD image "Dofbot NO.51 v1.0.1", 2024-08-22). Nothing on the Pi or in the container was
modified or executed; only `ls/find/grep/head/sed/wc/md5sum/file/strings/nm/unzip -l` were run, plus a
JSON-only notebook summariser piped in over stdin.

---

## 1. Overview

### Where the material lives

| Location | Size | What it is |
|---|---|---|
| **container** `dofbot:/root/Dofbot` | 196 MB | **The main English course**, numbered 0-9 chapters, 60 notebooks. The best starting point. |
| **container** `dofbot:/root/dofbot_ws/src` | 608 MB | The ROS1 "gameplay" workspace: IK server (`dofbot_info`), MoveIt (`dofbot_moveit`, `dofbot_config`), color/face/snake/garbage games (39 notebooks), MediaPipe, Astra depth/AR demos. Built: `devel/lib` has `dofbot_info`, `dofbot_moveit`, `dofbot_visual`. |
| **container** `dofbot:/root/catkin_ws/src` | 106 MB | The **mobile-app backend** demos: 11 `arm_*` folders that `YahboomArm.pyc` dispatches to. Loose Python 2 scripts, no notebooks. Only `arm_info` is a real built ROS package (it is the IK node running now). |
| **container** `dofbot:/root/Arm` | 65 MB | Runtime services: `YahboomArm.pyc` (Flask :6500 + TCP :6000 app server), `oled.py`, `camera.py`, `config.ini` (calibration), vendored `torchvision/` source tree (64 MB). |
| **container** `dofbot:/root/yahboomcar_ws` | 304 MB | **Decoy**: the wheeled-car (X3/X3plus) workspace. Ignore. |
| host `~/Yahboom_Project/1.OpenCV课程` | 12 MB | Chinese OpenCV course, 25 notebooks (Chinese copy of `/root/Dofbot/4.opencv` chapters 1-3 plus a `04进阶教程` "advanced" chapter with camera/face/color and CSI variants). |
| host `~/yolov5-USB`, `~/yolov5-CSI` | 19 MB, 22 MB | Stock Ultralytics YOLOv5 clones with `yolov5s.pt`; CSI copy has a Picamera2 patch in `utils/dataloaders.py`. |
| host `~/Demo`, `~/Demo_Python`, `~/Demo_Project` | 4.6 MB, 44 KB, 212 MB | Generic Raspberry Pi starter stuff (HelloWorld, ipywidgets, gpiozero LED/button). `Demo_Project` is just a 212 MB Python venv (`env/`). Not DOFBOT material. |
| host `~/Webcam`, `~/Camera_Web_Preview` | tiny | `fswebcam` snapshot script; stock Picamera2 MJPEG server (CSI only). |
| host `~/Bookshelf` | 55 MB | `BeginnersGuide-5thEd-Eng_v3.pdf` (official Raspberry Pi Beginner's Guide). Only PDF on the host. |
| host `~/Documents`, `~/Desktop` | empty / 120 MB | `Documents` is empty. `Desktop` holds only "Old Firefox Data" (a browser profile). No course material. |
| host `~/robot` | 1.7 MB | **User's own code** (not vendor): `dofbot-tracker` (ROS1 color tracker), `dofbot_oled`, `hw_lessons`, `Docker_Ros.sh`, `CLAUDE.md`. Also `~/dofbot_ws` (the ROS 2 `dofbot_hw` driver, user's). |

Docker images present: `yahboomtechnology/ros-melodic:dofbot` (8.3 GB, in use), `ros-melodic:1.2`
(shares layers), `ros2-foxy:2.0.1` (5.6 GB, unused), plus the user's `dofbot-ros:pi` and `ros:jazzy-ros-base`.

### Counts

- **Vendor notebooks:** ~124 real ones. 60 in `/root/Dofbot`, 39 in `/root/dofbot_ws/src`, 25 in
  `~/Yahboom_Project`. Also 6 stock YOLOv5 tutorials, 3 generic Pi demos, 9 deleted copies in
  `/root/.local/share/Trash`.
- **Python scripts:** 31 in `catkin_ws/src`, 76 in `dofbot_ws/src`, 17 in `/root/Dofbot`.
- **C++:** 7 real files in `dofbot_moveit/src`, plus `dofbot_info/src/dofbot_server.cpp` and
  `arm_info/src/kinemarics_arm.cpp`. Everything else counted as C++ is car/vendored code.
- **Launch files:** 35 in `dofbot_ws/src` (26 of them are the MoveIt Setup Assistant output in `dofbot_config`), 2 in `catkin_ws`.

### Languages and runtimes (inside the container)

- **ROS1 Melodic** (Ubuntu 18.04 base). Installed: `moveit_ros_move_group`, `moveit_commander`,
  `gazebo_ros`, `kdl_parser`, `rviz`, `cv_bridge`, `usb_cam`, `ar_track_alvar`.
- `python` = 2.7.17 (cv2 3.2.0). `python3` = 3.8.0 with cv2 4.9.0, TensorFlow 2.13.1, MediaPipe 0.10.9,
  dlib 19.24.99, pyzbar, `aip` (Baidu cloud SDK), and `Arm_Lib` 0.0.5 (egg). **No PyTorch in the container.**
- Host: Python 3.11.2, cv2 4.8.1, torch 2.1.2, mediapipe 0.10.9, ultralytics 8.0.227, picamera2. No ROS.
- Shebangs are inconsistent: `catkin_ws` and most `dofbot_ws` game scripts say `#!/usr/bin/env python`
  (Py2), sometimes with the broken form `# !/usr/bin/env python`. But the notebooks that import them run on the
  `python3` Jupyter kernel (all 124 notebooks declare kernel `python3`), so they actually run under 3.8.
  MediaPipe, MoveIt-Python and garbage (TF) code is Python 3.

---

## 2. Course map

Legend. **HW**: S = bus servos (I2C 0x15 via `Arm_Lib`), C = USB camera `/dev/video0`,
O = OLED 0x3c, V = I2C voice module (0x30, optional add-on), B = buzzer/RGB on the expansion board,
N = network cloud API. **Form**: NB = Jupyter notebook, LS = loose script, RN = ROS node/package.

### 2a. `/root/Dofbot`: the main English course (container)

| # | Lesson | Path (under `/root/Dofbot`) | Teaches | HW | Technique | Entry point | Form |
|---|---|---|---|---|---|---|---|
| 0 | Arm_Lib install | `0.py_install/` | Installs the servo driver library (`setup.py`, `Arm_Lib/Arm_Lib.py`, 492 lines, egg built for py3.8) | S | smbus I2C register protocol | `setup.py` | LS |
| 1 | Gamepad teleop | `1.telecontrol/4.arm_handle/arm_handle.ipynb` | Drive each joint from a USB gamepad | S | threaded joystick loop | notebook | NB |
| 2 | OLED | `2.sys_settings/1.OLED/oled.ipynb`, `oled.py`, `dofbot_oled.service` | Show CPU/RAM/IP on the SSD1306 | O | Adafruit_SSD1306 + PIL | notebook / systemd | NB+LS |
| 2 | Servo offset | `2.sys_settings/2.Offset/offset.ipynb` | Set the servo mid-point offsets (**writes servo EEPROM**) | S | `Arm_serial_servo_write_offset_switch` | notebook | NB |
| 3 | RGB, beep | `3.ctrl_Arm/1.rgb.ipynb`, `2.beep.ipynb` | Expansion-board RGB LED and buzzer | B | Arm_Lib | notebooks | NB |
| 3 | Servo write/read | `3.ctrl_Arm/3.ctrl_servo.ipynb`, `4.read_servo.ipynb`, `5.ctrl_all.ipynb` | Command one or all six servos; read positions back | S | Arm_Lib | notebooks | NB |
| 3 | Scripted motion | `3.ctrl_Arm/6.left_right.ipynb`, `7.dance.ipynb` | Timed joint sequences | S | hard-coded joint arrays | notebooks | NB |
| 3 | Teach mode | `3.ctrl_Arm/8.study_mode.ipynb` | Record poses by hand (torque off) and replay them | S | `Arm_Action_Study`/`Arm_Action_Mode` (firmware action groups) | notebook | NB |
| 3 | Pick/move/stack blocks | `3.ctrl_Arm/9.clamp_block.ipynb`, `10.move_block.ipynb`, `11.heap_up.ipynb` | Blind pick-and-place from fixed joint poses | S | hard-coded joint poses, no vision, no IK | notebooks | NB |
| 3 | Two-arm sync | `3.ctrl_Arm/12.sync_movement/A_arm_follow.py`, `B_arm_ctrl.py` | One arm mirrors another over a TCP socket | S | socket + servo read/write | scripts | LS |
| 4 | OpenCV basics | `4.opencv/1.OpenCV_basic/01-04_*.ipynb` | Read, write, JPEG quality, pixel access | none | cv2 | notebooks | NB |
| 4 | Geometric transforms | `4.opencv/2.Transform/01-07_*.ipynb` | Resize, crop, translate, mirror, affine, rotate, **perspective** | none | cv2 warpAffine/warpPerspective | notebooks | NB |
| 4 | Drawing and edges | `4.opencv/3.draw_picture/01-06_*.ipynb` | Gray, threshold, Canny/Sobel edges, drawing, text | none | cv2 | notebooks | NB |
| 4 | Image enhancement | `4.opencv/4.image/01-07_*.ipynb` | Histograms, equalisation, inpainting, brightness, skin smoothing, Gaussian/median filtering | none | cv2 | notebooks | NB |
| 5 | Kinematics | `5.kinematics/` | **Empty directory.** The kinematics chapter is missing; its content lives in `dofbot_ws/src/dofbot_info` and `dofbot_moveit` | n/a | n/a | n/a | n/a |
| 6 | Camera test | `6.AI_Visual/0.camera_test.ipynb` | Open `/dev/video0`, show frames in a widget | C | cv2.VideoCapture(0) | notebook | NB |
| 6 | Gesture action / stack | `6.AI_Visual/1.gesture_action.ipynb`, `2.gesture_stack.ipynb`, `4.Gesture recognition.ipynb` | Hand gesture triggers an arm action or a stack | S C N | **Baidu AipBodyAnalysis cloud gesture API** (not local ML) | notebooks | NB |
| 6 | Color grab | `6.AI_Visual/3.color_grab.ipynb` | Detect a colored block, grab it | S C | HSV threshold, fixed pose grab | notebook | NB |
| 6 | Color recognition | `6.AI_Visual/5.Color recognition.ipynb` | HSV color detection only | C | HSV inRange + contours | notebook | NB |
| 6 | Face recognition | `6.AI_Visual/6.Face recognition.ipynb` + `face_follow.py` | Face tracking with the arm | S C | Haar cascade + PID | notebook | NB |
| 6 | Garbage identification | `6.AI_Visual/7.Garbage identification.ipynb` + `single_garbage_identify.py`, `garbage_identify.py` | Classify 16 garbage items and sort them | S C | **YOLOv4-tiny (Keras/TF2)** `garbage.h5` + IK service | notebook | NB |
| 6 | Object recognition | `6.AI_Visual/8.Object recognition.ipynb` + `Object_recognition.py` | COCO object detection | C | **YOLOv4-tiny Darknet via cv2.dnn** (`yolov4-tiny.cfg/.weights`, 320x320) | notebook | NB |
| 7 | Voice basics | `7.Voice_control_basics/1-5_*.ipynb` | Voice module: loop recognition, wake word, Chinese/Pinyin/English TTS | V | smbus to 0x30 | notebooks | NB |
| 8 | Voice control | `8.Voice_advanced_control/1-4_*.ipynb` | Voice commands drive the arm; "memory learning" of poses | S V | smbus + Arm_Lib | notebooks | NB |
| 9 | Voice + vision | `9.Voice_AI_interaction/1-3_*.ipynb` | Say a color, see it, grab it, announce it; voice-commanded stacking | S C V | HSV + voice | notebooks | NB |

### 2b. `/root/dofbot_ws/src`: ROS1 gameplay workspace (container)

Most game folders ship each notebook twice, once English-named and once Chinese-named (for example `HSV_calibration.ipynb` / `HSV校准.ipynb`).

| Package | Teaches | HW | Technique | Entry point | Form |
|---|---|---|---|---|---|
| `dofbot_info` | FK/IK as a ROS service `dofbot_kinemarics` | none | **KDL, ChainIkSolverPos_LMA**, URDF | `launch/dofbot_server.launch`, `src/dofbot_server.cpp` | RN (C++) |
| `dofbot_moveit` | URDF viz, FK/IK demos, MoveIt Python/C++ API (set pose, plan, attached object, scene, cartesian path, multi-waypoint); `00_dofbot_move.py` bridges `/joint_states` to the real servos | S (00, 1-4.py) / none | MoveIt, KDL | `launch/dofbot_moveit.launch`, `scripts/00-04_*.py`, `scripts/1-4.py` (real-arm variants), `src/01-06_*.cpp`, `src/dofbot_kinematics_{fk,ik}.cpp` | RN |
| `dofbot_config` | MoveIt Setup Assistant package: `demo.launch`, `demo_gazebo.launch`, `gazebo.launch` | none | MoveIt 1 + OMPL/CHOMP, fake controllers | `launch/demo.launch` | RN |
| `dofbot_color_follow` | HSV calibration, color-block positioning, color tracking, voice target tracking | S C (V) | HSV + PositionalPID (Kp 1.9, Ki 0.3, Kd 0.35) on the pan/tilt servos | `Color_tracking.ipynb`, `HSV_calibration.ipynb`, `Color block positioning.ipynb` | NB + LS |
| `dofbot_color_identify` | **Color sorting**: find blocks, IK-grab, drop into color bins | S C (V) | Calibration square to perspective warp to pixel-to-metre map to IK service | `scripts/Color_sorting.ipynb` (`identify_target.py`, `identify_grap.py`) | NB + LS |
| `dofbot_color_sorting` | "You place, I grab" (你放我抓) sort, plus sorting with voice announcements | S C (V) | HSV + fixed poses | `Color_interaction.ipynb`, `你放我抓.ipynb` | NB + LS |
| `dofbot_color_stacking` | Pick colored blocks and stack them in a set order (`color_stacking.txt`) | S C | HSV + IK service | `scripts/Color_stacking.ipynb` | NB + LS |
| `dofbot_face_follow` | Face positioning, face following | S C | Haar cascade + PID | `Face_follow.ipynb`, `Face positioning.ipynb` | NB + LS |
| `dofbot_snake_follow` | "Lure the snake out" catch game: arm lunges at a colored target along y and snaps the gripper | S C | HSV + IK service in "follow" mode (`tar_z = 0.225`) | `scripts/Catch_game.ipynb` | NB + LS |
| `dofbot_garbage_yolov4_tiny` | Garbage sorting (multi and single item), with voice | S C (V) | YOLOv4-tiny Keras (`garbage.h5`, 16 classes) + IK | `Garbage_sorting.ipynb`, `Garbage_sorting_single.ipynb` | NB + LS |
| `dofbot_mediapipe` | 11 standalone perception demos: hands, pose, holistic, face mesh, eye detect, dlib 68 landmarks, face detect, Objectron, virtual paint, hand control, gesture recognition | C | MediaPipe 0.10, dlib, Haar | `scripts/01-11_*.py` | LS (some publish ROS topics) |
| `arm_mediapipe` | Hand/pose landmarks drive the arm | S C | MediaPipe + `arm_driver.py` (ROS to Arm_Lib) + `web_video_server` | `launch/mediaArm.launch` | RN (**launches are broken**, see Gotchas) |
| `dofbot_visual` | Astra depth camera, point clouds, AR markers, QR codes, SSD-MobileNet and OpenPose detection | Astra (absent), C | cv2.dnn TF graphs, ar_track_alvar, pyzbar | `launch/*.launch`, `detection/target_detection.py`, `simple_qrcode/*.py` | RN + LS |
| `yahboomcar_description`, `yahboomcar_msgs` | Car URDF (153 MB meshes) and the msgs that `arm_mediapipe` depends on | none | n/a | n/a | RN (decoy, msgs needed) |
| `yolov4-tiny-tf2.zip` | 70 MB archive (presumably the training code the garbage model came from) | n/a | n/a | n/a | n/a |

### 2c. `/root/catkin_ws/src`: phone-app backend demos (container)

Launched by `YahboomArm.pyc` (Flask :6500, TCP :6000) when the Yahboom mobile app sends a mode
command. Older, Python-2-flavoured versions of the `dofbot_ws` games.

| Folder | Teaches | HW | Technique | Entry | Form |
|---|---|---|---|---|---|
| `arm_info` | **IK node currently running** (`/kin`, service `get_kinemarics`) | none | KDL LMA, `urdf/arm.urdf` | `launch/arm_kin.launch`, `src/kinemarics_arm.cpp` | RN (C++) |
| `arm_action_group` | Pre-recorded motion routines (600-line script) | S | joint arrays | `demo_action_group.py` | LS |
| `arm_color_follow` | Color tracking | S C | HSV + PID | `color_follow_ctrl.py` | LS |
| `arm_color_grab` | Grab a block of a chosen color | S C | HSV, fixed poses | `demo_grab.py` | LS |
| `arm_color_identify` | Color sorting with calibration (`Calibration.py`, 367 lines) | S C | HSV + perspective + IK | `scripts/color_identify.py` | RN-ish scripts |
| `arm_color_sorting` | Sort by color, fixed poses | S C | HSV | `color_sorting.py` | LS |
| `arm_color_stacking` | Color stacking | S C | HSV + IK | `scripts/color_stacking.py` | RN-ish |
| `arm_face_follow` | Face follow | S C | Haar + PID | `face_follow.py` | LS |
| `arm_gesture_action`, `arm_gesture_stacking` | Gesture-triggered actions or stacking | S C N | Baidu cloud gesture + pygame audio | `demo_gesture.py`, `demo_stack.py` | LS |
| `arm_garbage_identify` | Garbage sorting | S C | YOLOv4-tiny Keras + IK | `garbage_identify.py` | LS |
| `arm_snake_follow` | Snake catch game | S C | HSV + IK | `scripts/snake_ctrl.py` | RN-ish |

### 2d. Host-side material

| Item | Path | Teaches | HW | Technique | Entry | Form |
|---|---|---|---|---|---|---|
| OpenCV course (Chinese) ch.1-3 | `~/Yahboom_Project/1.OpenCV课程/01入门`, `02几何变换`, `03图片处理和绘制文字线段` | Same as `/root/Dofbot/4.opencv` ch.1-3 (Chinese names, 18 notebooks) | none | cv2 | notebooks | NB |
| OpenCV advanced | `~/Yahboom_Project/1.OpenCV课程/04进阶教程` | Camera, HSV color recognition (USB and CSI), Haar face detection (USB and CSI) + 5 Haar XMLs | C | cv2 / Picamera2 | `Camera.ipynb`, `Color_recognition_USB.ipynb`, `face_detaction.ipynb` | NB |
| YOLOv5 | `~/yolov5-USB` (correct variant), `~/yolov5-CSI` | Stock Ultralytics YOLOv5 (detect/train/export/val, classify, segment) | C | YOLOv5s, PyTorch (host torch 2.1.2) | `python detect.py --weights yolov5s.pt --source 0` | LS |
| Pi basics | `~/Demo`, `~/Demo_Python` | HelloWorld (C and Py), ipywidgets, gpiozero LED/PWM/button | GPIO | n/a | scripts | LS/NB |
| User's own | `~/robot/dofbot-tracker`, `~/robot/dofbot_oled`, `~/projects/` | Not vendor material (color tracker ROS package, OLED daemon, Feb 2026 learning scripts) | | | | |

---

## 3. Reusable assets

### URDF and meshes: two different robot models

| File | Meshes | Notes |
|---|---|---|
| `/root/dofbot_ws/src/dofbot_info/urdf/dofbot.urdf` (233 lines) | `dofbot_info/meshes/*.STL`, 60 MB | **Already ported** to laptop `~/dofbot_ws/src/dofbot_description` (mesh md5s match). Also duplicated in `dofbot_moveit/`. |
| `/root/catkin_ws/src/arm_info/urdf/arm.urdf` | `arm_info/meshes/*.STL`, 16 MB | A **different, older model**. It uses different joint origins (joint1 z = 0.06605 vs 0.064, joint2 z = 0.04145 vs 0.0435, link5 tip offset -0.07385 vs -0.18385) and different meshes. **This is the one the running `/kin` IK node uses.** |

Both models have **5 revolute joints (joint1-joint5) and no gripper joint**. All limits are ±1.5708 rad, except joint5, which is -1.5708 to 3.1416 (wrist roll, 270° servo). Joint convention: `rad = (servo_deg - 90) * pi/180`.

### IK server: `dofbot_info/src/dofbot_server.cpp` (111 lines)

- It is a thin ROS service wrapper (`dofbot_kinemarics`, srv `dofbot_info/kinemarics.srv`) around
  `libdofbot_kinemarics.so`, a **prebuilt aarch64 shared library with no source**. Only the header
  `dofbot_kinemarics.h` exists. The same `.so` (md5 `cf1f6285…`) is copied into `arm_info`, `dofbot_info` and `dofbot_moveit`.
- `nm -DC` of the `.so` shows it uses **KDL**: `kdl_parser` builds a chain from the URDF,
  `ChainFkSolverPos_recursive` does FK, and **`ChainIkSolverPos_LMA`** (Levenberg-Marquardt) does IK. It
  **re-parses the URDF on every call**, from a hardcoded absolute path.
- Request: `kin_name` ("fk" or "ik"), `tar_x/y/z`, `cur_joint1..6`. Response: `joint1..6`, `x, y, z, Roll, Pitch, Yaw`.
- FK: servo degrees go to radians (`(deg-90)*pi/180`), then to xyz+RPY.
- IK is **not general 6-D IK**. It is a grasp heuristic:
  - Grasp roll = `2.5 * tar_y*100 - 207.5` degrees, a linear function of reach so the gripper tilts more for far targets. Pitch and yaw are 0.
  - Target z is **forced to 0.01 m** (table height).
  - If `tar_z >= 0.2`, it switches to "front/back follow" mode: it uses the given xyz with roll = -90° (the snake game uses this).
  - `arm_info/kinemarics_arm.cpp` (the running one) also subtracts a 0.12 m gripper length along the approach direction. `dofbot_info` has that commented out. So the two servers return different angles for the same target.
  - "End effector" means the joint-5 rotation centre, not the gripper tip. Output angles can exceed the servo range (a comment admits it). There is no clamping.
- **Porting advice:** do not port the `.so`. On the laptop, use PyKDL/KDL or, better, write a
  closed-form IK. With the base yaw factored out, the arm is a 3-link planar chain (link lengths 0.08285, 0.08285,
  ~0.18 m to the tip) plus wrist roll, which is a textbook exercise. Also try MoveIt 2 with the KDL or
  `pick_ik` plugin. Keep the "approach pitch as a function of reach" idea.

### MoveIt config: `/root/dofbot_ws/src/dofbot_config`

- `config/dofbot.srdf`: group `dofbot` = virtual_joint + joint1-5; named states `up` (all 0) and
  `down` (joint2 = -1.5708); virtual joint world to base_link (fixed). **No end-effector or gripper group.**
- `config/kinematics.yaml`: `kdl_kinematics_plugin/KDLKinematicsPlugin`, resolution 0.005, timeout 0.005.
- `config/joint_limits.yaml`: all joints max_velocity 1 rad/s, no accel limits, default scaling 0.1.
- `config/ros_controllers.yaml`: `dofbot_controller` FollowJointTrajectory on joint1-5; `fake_controllers.yaml`.
- `config/ompl_planning.yaml`, `chomp_planning.yaml`, `sensors_3d.yaml`; `scene/floor.scene`, `shape.scene`; `launch/demo_gazebo.launch`.
- MoveIt 1 Setup Assistant output. For MoveIt 2, regenerate with the MoveIt 2 Setup Assistant from
  the laptop URDF, then copy over the SRDF states, limits and scenes.

### Calibration files

| File | Content |
|---|---|
| `/root/Arm/config.ini` | App-server calibration: `g_calibratethreshold = 240`; HSV red `0,43,46,16,255,255`, green `50,50,115,86,253,255`, blue `96,118,143,108,253,255`, yellow `21,90,179,32,253,255`; `g_calibratexy = 95,132` |
| `*/HSV_config.txt` (in color_follow, color_identify, color_sorting, color_stacking, snake_follow) | Per-game HSV ranges, e.g. color_identify: red `[0,187,110,8,255,255]`, green `[39,117,86,93,253,255]`, blue `[89,212,115,115,255,255]`, yellow `[0,86,226,28,253,255]` |
| `*/XYT_config.txt` (color_identify, color_stacking, garbage) | Calibration pose: servo1/servo2 angles for the "look at the calibration square" pose + binarisation threshold (e.g. `x=94 y=128 thresh=140`) |
| `dofbot_color_stacking/scripts/color_stacking.txt` | Stacking color order |
| host `~/color_hsv.txt` | `0, 127, 235, 184, 253, 255` (user-generated, Feb 2026) |

**The camera-to-table mapping** (`dofbot_config.py` + `identify_target.py`) is the key piece to understand before replacing it:
1. The arm moves to pose `[x, y, 0, 0, 90, 30]` from XYT_config. The camera is wrist-mounted, so this is an eye-in-hand look-down pose.
2. The big bright square on the Yahboom mat is found by threshold + largest contour + `approxPolyDP`, and its 4 corners are warped to 640x480 with `getPerspectiveTransform`.
3. A block's pixel centre (px, py) in the warped image goes to metres as **`x = (px-320)/4000`, `y = (480-py)/3000*0.8 + 0.19`**, and that is sent to the IK service.

This is a hand-tuned affine map tied to the vendor mat. A port should replace it with camera
intrinsics (checkerboard) plus a hand-eye or table-plane homography (e.g. ArUco).

### Trained models and weights

| Path | Size | What |
|---|---|---|
| `/root/Dofbot/6.AI_Visual/model0.pt` | 58.9 MB | PyTorch zip. Pickled classes `models.yolo` / `models.common.Conv/BottleneckCSP`, references `yolov5s.yaml`, so it is **a YOLOv5 checkpoint (probably with optimizer state or FP32)**. **Not referenced by any notebook or script.** Classes unknown; check on the laptop with torch. |
| `/root/Dofbot/6.AI_Visual/yolov4-tiny.weights` + `yolov4-tiny.cfg` + `classes.txt` | 24.3 MB | Darknet COCO YOLOv4-tiny (80 classes; `classes.txt` has 79 lines), for cv2.dnn |
| `.../model_data/garbage.h5` | 23.8 MB | **Keras YOLOv4-tiny, 16 garbage classes**: Zip_top_can, Old_school_bag, Newspaper, Book, Toilet_paper, Peach_pit, Cigarette_butts, Disposable_chopsticks, Egg_shell, Apple_core, Watermelon_rind, Fish_bone, Expired_tablets, Expired_cosmetics, Used_batteries, Syringe (`garbage.txt`), anchors `yolo_anchors.txt` |
| `.../model_data/yolov4_tiny_weights_coco.h5`, `_voc.h5` | 24.4 / 23.9 MB | Keras pretrained backbones (transfer-learning starting points) |
| The 3 `.h5` files above, copied again | 3 x 72 MB | Identical copies in `/root/Dofbot/6.AI_Visual/model_data`, `/root/dofbot_ws/src/dofbot_garbage_yolov4_tiny/model_data`, `/root/catkin_ws/src/arm_garbage_identify/model_data` |
| `/root/dofbot_ws/src/yolov4-tiny-tf2.zip` | 70.6 MB | Presumably the Keras YOLOv4-tiny training repo |
| `/root/dofbot_ws/src/dofbot_visual/detection/frozen_inference_graph.pb` | 69.7 MB | SSD-MobileNet-v2 COCO (TF1 frozen graph, cv2.dnn) |
| `/root/dofbot_ws/src/dofbot_visual/detection/graph_opt.pb` | 7.8 MB | OpenPose body model (cv2.dnn); `OpenPose.pdf` 1.4 MB alongside |
| `/root/dofbot_ws/src/dofbot_mediapipe/scripts/file/shape_predictor_68_face_landmarks.dat` | 99.7 MB | dlib 68-point face landmarks |
| `~/yolov5-USB/yolov5s.pt`, `~/yolov5-CSI/yolov5s.pt` | 14.8 MB each | Stock COCO YOLOv5s |
| Haar cascades | small | `~/Yahboom_Project/.../04进阶教程/haarcascade_{frontalface_default,eye,eye_tree_eyeglasses,profileface,fullbody}.xml`, plus copies in face_follow folders |
| `dofbot_visual/Marker/MarkerData_*.png/.xml` | small | ar_track_alvar markers 0-17 (printable) |

**No datasets** (images plus labels) for the garbage model are on the device. Only the trained weights
and a few sample images exist (`yolov5-*/data/images`, `4.opencv/*/yahboom.jpg`, `dofbot_visual/detection/person.jpg`).
Retraining garbage detection needs a new dataset.

### Other reusable code

- `Arm_Lib/Arm_Lib.py` (`/root/Dofbot/0.py_install/Arm_Lib/`): the full I2C register map for 0x15:
  servo write/read (0x10+id), write6 array, offsets, torque, set ID, RGB, buzzer, action-group
  study/replay, PWM servo. It is the reference for the ROS 2 `dofbot_hw` driver (already used).
- `PID.py` (PositionalPID/IncrementalPID), used by all follow demos.
- `dofbot_moveit/scripts/00_dofbot_move.py`: the simplest `/joint_states` to servo bridge (the pattern `dofbot_hw` replaces).
- YahboomArm app-server **source** exists despite the `.pyc`: `/root/Arm/.ipynb_checkpoints/YahboomArm-checkpoint.py` (1090 lines, identical to `/root/.local/share/Trash/files/YahboomArm.py`). It documents the app's TCP command protocol (`$..#` framed hex commands, cmd "00"-"xx").

---

## 4. Port to ROS 2 + laptop GPU: assessment

Target split: **Pi** = `dofbot_hw` (servo I/O, safety, `/joint_states`) + camera capture/publish
(compressed image). **Laptop** (RTX 3070 Ti, CUDA 12.4, PyTorch in Docker) = perception, IK,
planning, calibration, simulation, training.

| Lesson group | On the Pi | On the laptop | GPU benefit | Can simulate without the arm? |
|---|---|---|---|---|
| Arm_Lib / servo control / teach mode (ch.3) | Everything I2C (already `dofbot_hw`). Teach mode = torque-off + read loop, add as a driver service | Scripted sequences as trajectory clients | None | Yes, trajectories in RViz/Gazebo with the URDF |
| Offset calibration (ch.2) | Must stay on the Pi (EEPROM write) and be done manually | n/a | None | No |
| OLED (ch.2) | Stays on the Pi (user's `dofbot_oled`) | n/a | None | n/a |
| OpenCV course (ch.4, `Yahboom_Project`) | nothing | Run anywhere; pure image notebooks | Negligible | Yes (static images) |
| HSV color detect / follow / face follow | Camera publish only | HSV + PID or visual servoing node, closing the loop over the network (latency matters, see `LAB-NOTES` rtt tests) | Low (CPU fine); nice to have for higher frame rate | Partly: fake camera or Gazebo camera plugin with colored boxes |
| Color sorting / stacking / snake / "you place I grab" | Camera + driver | Detection, pixel-to-table mapping (replace with a proper homography), IK, pick/place state machine | Low | **Yes**: MoveIt 2 + Gazebo with colored cubes is the ideal testbed before touching hardware |
| IK service / MoveIt demos (`dofbot_info`, `dofbot_moveit`, `dofbot_config`) | none | All of it: analytic IK node, MoveIt 2 config, cartesian and scene demos | None | **Fully** (fake controllers, then Gazebo) |
| Garbage sorting (YOLOv4-tiny Keras) | Camera | Re-implement with YOLOv5/v8 in PyTorch; train on a new garbage dataset | **High**: training plus full-rate inference (Pi TF is slow) | Detection can be tested on recorded bags |
| Object recognition (YOLOv4-tiny cv2.dnn), `~/yolov5-USB`, `model0.pt` | Camera | Ultralytics YOLO on CUDA at 30+ fps full-frame | **High** | Yes, on recorded video |
| MediaPipe hand/pose/face (`dofbot_mediapipe`, `arm_mediapipe`) | Camera | MediaPipe on the laptop (the Python GPU delegate is limited on Linux, but the laptop CPU alone beats the Pi); gesture to arm commands | Medium (CPU laptop already big win) | Arm response can be simulated in RViz |
| Gesture action/stack (Baidu cloud) | n/a | Replace the cloud call with a local MediaPipe gesture recogniser | Medium | Yes |
| Voice (ch.7-9) | The I2C voice module (0x30) is Pi hardware, if fitted. Otherwise replace with laptop mic + Whisper | Whisper/TTS on the GPU if the module is not used | Medium (Whisper) | Yes |
| Astra depth / point clouds / AR (`dofbot_visual`) | Needs an Astra camera, **not present** | ArUco/AR tags on the laptop are useful for hand-eye calibration | Low | Yes |
| Two-arm sync | n/a (only one arm) | Skip | n/a | n/a |

**Biggest GPU wins:** (1) YOLO training for a custom pick-and-place object set; (2) full-frame-rate
detection feeding a grasp pipeline; (3) Gazebo/MoveIt 2 simulation running alongside perception.

---

## 5. Suggested learning order

1. **Hardware and protocol** (prereq: none): `/root/Dofbot/3.ctrl_Arm` 3-5 (write/read), `Arm_Lib.py`
   register map, `8.study_mode`. Read these; the user's `dofbot_hw` already covers them.
   Then `9-11` (blind pick/place from fixed poses) to see why perception plus IK are needed.
2. **Robot model** (prereq: 1): `dofbot_info/urdf/dofbot.urdf` in RViz (already on the laptop). Relate servo
   degrees to URDF radians and FK by hand.
3. **Kinematics** (prereq: 2): read `dofbot_server.cpp` and `dofbot_moveit/src/dofbot_kinematics_{fk,ik}.cpp`.
   Write an analytic IK for the laptop and cross-check against KDL LMA. (Chapter 5 of the course is empty, so this is self-directed.)
4. **Motion planning** (prereq: 3): `dofbot_config` + `dofbot_moveit/scripts/01-04_*.py` and `src/02-06_*.cpp`,
   re-done in MoveIt 2 with fake controllers, then Gazebo, then real via `dofbot_hw`.
5. **Image fundamentals** (prereq: none, parallel with 2-4): `/root/Dofbot/4.opencv` ch.1-4. Focus on
   `2.Transform/07_perspectivity` (needed for step 7), thresholding, contours.
6. **Color perception** (prereq: 5): `6.AI_Visual/5.Color recognition`, `dofbot_color_follow/HSV_calibration`,
   `Color block positioning`. Then closed-loop following (`Color_tracking`, face follow), which the user's tracker already does.
7. **Camera-to-world** (prereq: 3, 6): the calibration-square and perspective method in `dofbot_config.py` +
   `identify_target.py`. Then replace it with intrinsics + ArUco/homography.
8. **Perception-driven pick and place, color** (prereq: 4, 7): `dofbot_color_identify` (sorting), then
   `dofbot_color_stacking` (adds ordering and z-stacking), then `dofbot_snake_follow` (dynamic target). Do these in Gazebo first.
9. **Learned perception** (prereq: 8): `6.AI_Visual/8.Object recognition`, then `~/yolov5-USB`, then
   garbage sorting. Retrain YOLO on the laptop GPU for your own objects and plug it into the step 8 pipeline.
10. **HRI extras** (optional): MediaPipe hand/pose control (`dofbot_mediapipe` 01, 10, 11; `arm_mediapipe`), voice (ch.7-9).

---

## 6. Gotchas

- **Two IK servers with different behaviour.** The running node is `arm_info` (`/kin`, service
  `get_kinemarics`, `arm.urdf`, 0.12 m tool offset). The `catkin_ws` app demos call it. The `dofbot_ws` notebooks
  (`identify_target.py`, `stacking_target.py`, snake, garbage) call **`dofbot_kinemarics`** from
  `dofbot_info`, which is **not started by default**, and it uses a different URDF and no tool offset.
- **Closed-source kinematics.** `libdofbot_kinemarics.so` is aarch64-only with no source. It cannot run on the x86 laptop, so it has to be reimplemented.
- **No gripper in any URDF.** Both are 5-DOF. `00_dofbot_move.py` indexes `msg.position[5]` (gripper, `*116+180`), so it
  will IndexError with the 5-joint URDF unless `/joint_states` carries 6 entries.
- **Broken launch files:** `arm_mediapipe/launch/01_HandCtrlArm.launch` and `02_PoseCtrlArm.launch` reference
  `01_HandCtrlArm.py` / `02_PoseCtrlArm.py`, which don't exist (the scripts are `HandCtrl.py`, `PoseArm.py`).
  `arm_mediapipe` also depends on `yahboomcar_msgs` (from the car decoy).
- **`/root/Dofbot/5.kinematics` is empty.**
- **Cloud dependency:** gesture demos (`6.AI_Visual/1,2,4`, `arm_gesture_*`) call Baidu `AipBodyAnalysis` with
  **hardcoded APP_ID/API_KEY/SECRET_KEY** in `gesture_action.py`/`gesture_stack.py` (and the notebooks). Treat these as secrets. They probably won't work outside China anyway.
- **Voice chapters need an optional I2C voice module at 0x30**, which is not on this bus (i2cdetect shows only 0x15 and 0x3c).
- **`dofbot_visual` targets an Orbbec Astra depth camera**, which is not present. Several of its launches are car-derived.
- **Hardcoded paths:** `dofbot_server.cpp` (`/root/dofbot_ws/...`), `arm_info` (`/root/catkin_ws/...`), `dofbot_kinematics_ik.cpp` (`/home/dofbot/dofbot_ws/...`, a path that doesn't exist here). Most `dofbot_ws` notebooks
  use absolute `/root/dofbot_ws/src/...` config paths. `Object_recognition.py` and `garbage_identify.py` load models by relative path (cwd-dependent).
  `YahboomArm` appends Python 2.7 dist-packages to `sys.path`.
- **Python 2 vs 3 confusion:** `#!/usr/bin/env python` (Py2.7, cv2 3.2) shebangs on scripts that
  are imported by Python 3.8 notebooks. `# !/usr/bin/env python` (space) appears in many files, which makes the shebang invalid.
  The catkin_ws devel only has `python2.7` dist-packages for generated srv types.
- **`.pyc` without obvious source:** `/root/Arm/YahboomArm.pyc` (Python 3.8 magic `55 0d 0d 0a`) and `camera.pyc`.
  The source is recoverable from `/root/Arm/.ipynb_checkpoints/YahboomArm-checkpoint.py` (plus `_copy`, `_1125`, `-191130` variants) and the Trash.
  `arm_color_grab/color_grab.pyc` sits beside its `.py`.
- **YahboomArm ignores SIGTERM/SIGINT** (per LAB-NOTES) and contends for I2C with any other servo writer.
- **Duplicates everywhere:** each `dofbot_ws` game has English- and Chinese-named copies of the same notebook.
  The OpenCV course exists in Chinese on the host and in English in the container. The garbage models are stored 3 times (~216 MB).
  `catkin_ws/arm_*` are older copies of the `dofbot_ws/dofbot_*` games. `yahboomcar_ws` and `yahboomcar_description`
  duplicate the MediaPipe, visual and detection files. There are 9 deleted notebooks in `/root/.local/share/Trash`.
- **CSI vs USB:** the camera is USB (`/dev/video0`). `~/yolov5-CSI` (Picamera2-patched `utils/dataloaders.py`), `face_detaction-CSI.ipynb`,
  `Color_recognition_CSI.ipynb`, `Camera_CSI.py`, `~/Camera_Web_Preview/mjpeg_server.py` are the wrong variant.
  `~/yolov5-USB` differs from CSI only in `dataloaders.py` and the `runs/` outputs.
- **Chinese-only docs:** code comments are mostly bilingual in `dofbot_ws`. The C++ (`dofbot_server.cpp`) and the voice notebooks
  (ch.7-9 markdown like `# 定义模块的设备地址和寄存器地址`, "define the module's device and register addresses") are Chinese-only.
  `~/Version.txt` is bilingual. `~/Yahboom_Project` notebooks reference a `../../logo.png` that isn't there.
- **Offset notebook writes EEPROM** (`2.sys_settings/2.Offset/offset.ipynb`, also `~/Temp/offset.ipynb`). Never run it casually.
- **Pixel-to-metre constants** (`/4000`, `/3000*0.8+0.19`) and the 320/240 corner-classification assume 640x480 and the vendor mat. Any resolution change silently breaks them.
- **Container ROS only sourced in interactive shells** (`docker exec dofbot bash -ic ...`). No torch in the container (it is on the host and the laptop).
- `~/Demo_Project` (212 MB) is just a venv, and `~/Desktop` (120 MB) is an old Firefox profile. Neither is course material.
