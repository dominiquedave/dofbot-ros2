# DOFBOT lab notes

## 2026-09-26 — Phase 1: laptop <-> Pi ROS 2 link (Wi-Fi)

Setup: laptop osrf/ros:jazzy-desktop, Pi 5 ros:jazzy-ros-base, both `--network host`,
ROS_DOMAIN_ID=42, default RMW (Fast DDS, multicast discovery). Router SpectrumSetup-2A, 5 GHz ch 44.
Laptop link -71 dBm / 206 Mbit/s; Pi link signal 69/100, 540 Mbit/s.

/chatter pub/sub works in both directions. Multicast discovery works on this router, so Zenoh isn't needed.

Round trip laptop -> Pi -> laptop, 20 Hz for 30 s (`src/latency/rtt_ping.py` + `rtt_echo.py`):

| Layer        | min | median | mean | p95  | p99  | max   | loss        |
|--------------|-----|--------|------|------|------|-------|-------------|
| ROS 2 (DDS)  | 2.7 | 7.7    | 9.5  | 15.6 | 52.8 | 119.9 | 5/600 (0.8%)|
| ICMP ping    | 2.4 | —      | 7.8  | —    | —    | 67.6  | 0/600       |

- 2 of 595 ROS round trips were over 100 ms (Wi-Fi spikes, as the plan predicted).
- ICMP lost nothing, so the 5 ROS losses are most likely pings published before
  discovery finished matching the nodes (5 pings at 20 Hz = the first 250 ms). Not yet confirmed.
- DDS adds only about 2 ms over raw ICMP on average; the Wi-Fi hop dominates.

Watchdog implication: p99 is about 53 ms but single spikes reach about 120 ms. A timeout
under about 150 ms would cause false stops. Candidate: 300 ms (2.5x the worst observed).
Re-measure over the USB-C Ethernet cable if one is bought.

## 2026-09-26 — Phase 2: Pi arm driver + RViz (dry run verified; live run pending)

Built:
- Pi `src/dofbot_hw` (`arm_driver`): the only I2C owner. One thread sends the newest accepted
  command, otherwise reads one servo per 30 ms pass (every joint refreshes at ~5 Hz;
  /joint_states is published at 10 Hz). Register map from ~/robot/dofbot-tracker/nodes/dofbot_lib.py.
- Safety (all on the Pi, `safety.py`, 7 unit tests): clamp to `config/arm_driver.yaml` limits,
  reject steps > 20 deg from the *measured* position, 60 deg/s speed cap (min 300 ms per move),
  20 Hz rate limit, 300 ms watchdog, latching /estop (holds at measured position).
- Laptop `src/dofbot_description`: Yahboom URDF + meshes (mesh paths repointed),
  `ros2 launch dofbot_description display.launch.py` (add `gui:=true` for sliders without the Pi).
- Convention (Yahboom's dofbot_server.cpp): URDF rad = (servo deg - 90) * pi/180. Home pose
  (all servos 90) puts link5 straight up at z = 0.457 m, confirmed by TF.
- Launchers: Pi `./run-arm.sh [--live]` (named container, so a second driver is refused; --live
  stops YahboomArm; pauses the OLED daemon), `tools/jog.py`, `tools/sweep.py` on the laptop.

Dry-run results (driver reads the real arm, logs writes):
- joint1 +10 accepted (300 ms move); joint2 +60 rejected ("step 59.5 > 20"); e-stop latched, held,
  ignored the next command, cleared.
- Network drop (Pi drops UDP from the laptop for 3 s mid-sweep, `iptables`): watchdog tripped
  ~300 ms after the last command, no targets during the outage.

Bugs found and fixed:
1. `timeout` killed only the docker client; `bash` as container PID 1 ignores SIGTERM, so a driver
   container lived on. Two drivers reading I2C returned each other's replies (nonsense joint angles).
   Fix: `--init` on every container, and a fixed `arm_driver` container name.
2. Reliable QoS on /joint_commands queued the commands sent during the outage and delivered them in a
   burst on reconnect, so a 3 s old target was executed. Fix: best-effort subscription (sensor-data
   QoS). The retest resumed on the *current* target. /estop stays reliable on purpose.

Decided 2026-09-29 (see below): after a watchdog trip, the arm resumes as soon as commands return (each still
step- and speed-limited). The alternative is requiring an explicit re-arm. Decide before Phase 4
streams real IK targets.

## 2026-09-26 — Phase 2 live run: DONE

- `YahboomArm.pyc` ignores SIGTERM and SIGINT; only SIGKILL stops it. `run-arm.sh --live` now escalates
  TERM -> INT -> KILL and refuses to start if it survives. (Copies of the Pi scripts: `pi/`.)
- Base +10 deg: readback 99.3 vs target 99.8 (half a degree, readback resolution). RViz link1 yaw
  9.327 deg, so the model tracks the real arm. Back to home: 89.7.
- "Done when" test: base +15 deg sweep at 3 deg/s, Pi drops laptop UDP for 2 s mid-sweep.
  Cut at .84 -> watchdog .06 (220 ms) -> held at 94.3 deg for the entire outage -> reconnect ->
  caught up to the live target (94.3 -> 102.3 in ~400 ms, speed-capped) -> finished at 104.4
  (target 104.8) and held. Returned home to 90.2.
- The live driver was stopped afterwards. YahboomArm and the OLED daemon are off until
  `bash ~/Docker_Ros.sh` runs on the Pi.

## 2026-09-29 — Watchdog re-arm rule

Decision: a silence of up to 2 s (`rearm_after_s`) resumes on its own; anything longer, and start-up,
leaves the driver DISARMED until someone calls `/arm_enable` (std_srvs/Trigger). A short drop is Wi-Fi
jitter and the target has barely moved; after a long one the laptop may be chasing a goal nobody saw it
pick (Phase 4 IK stream).

- The silence clock counts every command *received*, accepted or not, so a live stream whose targets are
  all rejected (step limit) doesn't count as an outage. The watchdog hold still uses *accepted* commands.
- `rearm()` restarts the silence clock, so the command right after it is always in time. It is refused while
  the e-stop is latched.
- `jog.py` and `sweep.py` call `/arm_enable` first: a person running them *is* the re-arm. Automated nodes
  must never call it.
- 13 unit tests (6 new), pass on laptop and Pi.

Dry run on the real Pi (laptop UDP dropped with `iptables`, sweeps of joint1):
- Fresh driver, then `jog.py joint1 5`: armed, accepted; 2 s later "DISARMED" logged (a single jog then
  silence behaves the same as a drop, which is why the tools re-arm every time).
- 1 s drop mid-sweep: watchdog hold at +330 ms, stream resumed with no re-arm. One "rate limit" reject
  on reconnect (two queued packets arriving together), harmless.
- 3 s drop mid-sweep (19 deg at 0.8 deg/s): last move 96.1 deg at .585, hold at .891, DISARMED at 45.591,
  link back at 46.63, and every command after that was rejected ("call /arm_enable") until the sweep ended.
  The arm never caught up to the target it missed.
- Test gotcha: `ros2 topic pub --once` can exit before discovery completes, so its message never arrives.
  Use the tools (they wait for a subscriber) for tests.

## 2026-09-29 — Phase 3: camera on the Pi, YOLO on the laptop GPU: DONE

Camera: Microdia/Sonix USB 2.0 (0c45:6340), raw YUYV only (no MJPEG). `dofbot_camera` = v4l2_camera
(640x480, rgb8) + compressed transport (JPEG q80), launched by `pi/run-camera.sh`.
- **YahboomArm.pyc holds /dev/video0 open** ("Device or resource busy"), not only I2C. Its stop logic moved
  to `pi/stop-yahboom.sh`, used by both run-arm.sh --live and run-camera.sh.
- **The camera drops off USB when the arm moves** (disconnect at the end of the wrist sweep into the look-at pose;
  `throttled=0x0`, so a cable tug, not power). It re-enumerated as /dev/video1, so run-camera.sh now finds it by
  `/dev/v4l/by-id/` and maps it to /dev/video0 inside the container. TODO: add cable slack across the wrist.
- **The camera does 14.8 fps, not the 30 it advertises**: v4l2-ctl direct, bright scene, 320x240 and 640x480,
  every power-line/backlight/dynamic-framerate setting all gave exactly 14.79 fps. Hardware limit. (ROS measures 16-17.)

Pose: Yahboom's vision pose [90, 135, 20, 25, 90] driven with sweep.py (one joint at a time, 10 deg/s, live):
readback [90.2, 134.8, 20.1, 25.3, 89.8]. In this pose the camera looks level across the room, not down at the mat.

Wi-Fi link (`tools/cam_stats.py`, 30 s each, ~30 KiB/frame = 4 Mbit/s). Clock offset Pi - laptop = +4.2 ms
(+/- 1.5, one persistent ssh session; a fresh ssh per sample had 2.4 s RTT and was useless). Latency below
is laptop receive - Pi capture stamp, NOT offset-corrected (add ~4 ms):

| QoS | fps | worst gap | median | p95 | max |
|---|---|---|---|---|---|
| reliable | 16.0 | 244 ms | 11.4 | 21.6 | 181 ms |
| best effort | 16.7 | 88 ms | 11.0 | 13.5 | 39 ms |

Reliable retransmits a lost fragment and holds every later frame behind it; best effort drops the stale frame.
Perception subscribes best effort, depth 1.

YOLO11n (Ultralytics 8.4, same frame, imgsz 640, `tools/bench_yolo.py`; same detections on all three):

| Device | median | rate |
|---|---|---|
| Pi 5 CPU (throwaway container, torch CPU) | 309 ms | 3.2 fps |
| Laptop i7-12800H CPU | 31.8 ms | 31.5 fps |
| Laptop RTX 3070 Ti | 3.6 ms | 276 fps (86x the Pi) |

Live (`dofbot_perception/yolo_detector`, GPU): keeps up with every frame (16-17 fps, the camera is the limit),
inference 8.5 ms in the node (pre/post-processing plus the GPU idling between frames 60 ms apart),
**capture -> detection median 26 ms, p95 30-40 ms (~30 ms end to end with the clock offset)**.
Seen: banana 0.62, the figurine as "dog 0.47" (not a COCO class: unit 9 retraining).
One click: "DOFBOT Vision" (`vision.sh`): camera + detector + rqt_image_view, stops the camera on close.

## 2026-09-30 — Unit 6: colour detection + the ROS1 tracker rebuilt; unit 3 IK

`dofbot_perception/color_detector` (ROS1 vision_lib) + `dofbot_apps/color_follower` (ROS1 TrackingController),
laptop-side, on /image_raw/compressed and /joint_commands. Run: `ros2 launch dofbot_apps color_follow.launch.py`,
click the object in the viewer, `tools/jog.py arm`.

Ported with fixes:
- **Controller law**: ROS1 set an absolute angle (pan = 90 - k*err). With the camera on the arm the error
  shrinks as it turns, so it settles off-centre. Now incremental (target += k*err), unit-tested to converge.
- **Hue**: 0..179 in OpenCV (was clamped at 255), and red wraps (h_min > h_max = two inRange calls).
- **Learning ignores grey and near-black pixels.** A click on a blue package with white lettering learned
  H 97..167 S>=14 and matched the whole wall (blob 557 px); the retry learned V>=5. Now only S>=60, V>=50
  pixels vote, 10-90 % trimmed, and a patch with <30 % colour is refused.
- **Overexposure**: the camera's auto exposure clipped the bananas to white (S ~2, V 255): no colour to learn.
  backlight_compensation 0, brightness -60, gamma 72 -> banana S 107 -> 187. Applied by the launch file only
  (darker room; YOLO keeps the defaults).

Directions (look-at pose, bananas, ±5° jogs that returned to start): joint1 +5° -> object +75 px x;
joint4 +5° -> +69 px y. So pan_sign = tilt_sign = -1, ~0.07 deg/px (~43° horizontal FOV).

**Bug found in dofbot_hw: the servo board drops a write that follows another too closely.** The follower's
joint1+joint4 commands moved joint1 only; joint4 alone (once or streamed) always moved. Both orders failed
(the driver sorts by servo id). Fix: `ServoBus.write` waits WRITE_GAP_S = 10 ms after the previous write.
Retest: joint1+joint4 in one message moved both (19.8 -> 15.8; +2.7/+3.2 for +3/+4).

Live follow, 60 s, bananas static: 115/120 samples within 40 px of centre, settled at (322, 248).
One tilt overshoot at start (to 10.3°, back to 16.7° in ~6 s): image lags the servo by about one move.
If it matters, gain 0.4 -> 0.3.

The follower streams its target at 5 Hz even with the object out of view (intended control keeps the
watchdog quiet) and never calls /arm_enable; a person arms with `tools/jog.py arm`.

Unit 3: `dofbot_kinematics` (built by a sub-agent, reviewed): closed-form FK/IK from the dofbot_description
URDF, tool point = link5 origin (fingertips). 26 tests incl. an independent URDF-XML chain and PyKDL, 1000-config
round trips. Findings: straight-down picks can't reach table height inside the servo limits (z=0.02 needs
pitch -76° at 15 cm, -42° at 30 cm); the link5 collision mesh is offset 0.11 m from its visual (fix before MoveIt).
