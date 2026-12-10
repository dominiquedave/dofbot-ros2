"""Count servo-bus dropouts on the real arm: slow free-air moves, log every time a servo stops answering.

    ./ros-laptop.sh "python3 tools/bus_test.py --label cold-baseline"
    ... --moves 40 --speed 20                  number of pose-to-pose moves, deg/s

For the Yahboom support thread (servos 3-6 drop off the bus). Run the same test before and after each
hardware change (cable swap, servos 4-6 unplugged) so the counts compare. All poses keep the arm upright
(shoulder 80-100) so a frozen joint can't drive the tip into the table.

Dropout = a joint vanishes from /joint_states (arm_driver marks a servo lost after 3 failed reads and stops
publishing it). The test then stops commanding, waits up to --wait s for the bus to come back, re-arms and
carries on. Results print at the end and append one JSON line to tools/bus_runs.jsonl.
"""
import argparse
import json
import math
import os
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

HERE = os.path.dirname(os.path.abspath(__file__))
JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "gripper")
SERVO_ID = dict(zip(JOINTS, range(1, 7)))
RATE_HZ = 10.0
# Servo degrees: base, shoulder, elbow, wrist pitch, wrist roll, gripper. Upright, free air, every servo moves.
POSES = [
    (90, 90, 90, 90, 90, 90),
    (60, 90, 65, 65, 60, 60),
    (120, 100, 75, 110, 120, 120),
    (90, 80, 110, 70, 90, 60),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--moves", type=int, default=40)
    ap.add_argument("--speed", type=float, default=20.0, help="deg/s for the joint that moves furthest")
    ap.add_argument("--wait", type=float, default=15.0, help="s to wait for a lost servo to come back")
    ap.add_argument("--label", default="", help="what changed, e.g. cold-baseline, cable-swapped")
    a = ap.parse_args()

    rclpy.init()
    node = Node("bus_test")
    state = {"pos": {}, "names": set(), "t": 0.0}

    def on_js(m):
        state["pos"].update(zip(m.name, m.position))
        state["names"] = set(m.name)
        state["t"] = time.monotonic()

    node.create_subscription(JointState, "/joint_states", on_js, 10)
    pub = node.create_publisher(JointState, "/joint_commands", 10)
    cli = node.create_client(Trigger, "/arm_enable")

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def missing():
        return sorted(SERVO_ID[j] for j in JOINTS if j not in state["names"]) if state["t"] else list(range(1, 7))

    def arm():
        if not cli.wait_for_service(timeout_sec=3.0):
            raise SystemExit("no /arm_enable service: is run-arm.sh --live running on the Pi?")
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        r = fut.result()
        return bool(r and r.success), (r.message if r else "no reply")

    spin(2.0)
    if missing() or not pub.get_subscription_count():
        raise SystemExit(f"servos {missing()} not in /joint_states (or no driver): start it / power-cycle first")
    ok, msg = arm()
    if not ok:
        raise SystemExit(f"re-arm refused: {msg}")

    events, t_start, moves_done = [], time.monotonic(), 0
    print(f"bus test '{a.label}': {a.moves} moves at {a.speed} deg/s")
    for k in range(a.moves):
        target = [math.radians(d - 90) for d in POSES[(k + 1) % len(POSES)]]
        start = [state["pos"][j] for j in JOINTS]
        span = max(abs(t - s) for t, s in zip(target, start))
        n = max(1, math.ceil(math.degrees(span) / (a.speed / RATE_HZ)))
        t0, lost = time.monotonic(), None
        for i in range(1, n + 1):
            f = i / n
            pub.publish(JointState(name=list(JOINTS), position=[s + f * (t - s) for s, t in zip(start, target)]))
            spin(max(0.0, t0 + i / RATE_HZ - time.monotonic()))
            if missing():
                lost = missing()
                break
        if lost is None:
            spin(0.5)                      # let the last step land; a dropout often shows right after a move
            lost = missing() or None
        if lost is None:
            moves_done += 1
            print(f"  move {k + 1:2d}/{a.moves} ok")
            continue
        t_lost = time.monotonic()
        ev = {"move": k + 1, "t_s": round(t_lost - t_start, 1), "servos": lost, "mid_move": i < n}
        print(f"  move {k + 1:2d}: DROPOUT servos {lost} at {ev['t_s']} s ({'mid-move' if ev['mid_move'] else 'after move'})")
        while missing() and time.monotonic() - t_lost < a.wait:
            spin(0.2)
        if missing():
            ev["recovered"] = False
            events.append(ev)
            print(f"  servos {missing()} still lost after {a.wait:.0f} s: stopping. Power-cycle the arm.")
            break
        ev["recovered"], ev["lost_s"] = True, round(time.monotonic() - t_lost, 1)
        events.append(ev)
        print(f"  back after {ev['lost_s']} s; re-arming")
        spin(0.5)
        ok, msg = arm()
        if not ok:
            print(f"  re-arm refused ({msg}): stopping")
            break

    elapsed = round(time.monotonic() - t_start, 1)
    summary = {"when": time.strftime("%Y-%m-%d %H:%M"), "label": a.label, "moves_ok": moves_done,
               "moves_asked": a.moves, "speed": a.speed, "elapsed_s": elapsed, "dropouts": len(events),
               "events": events}
    with open(os.path.join(HERE, "bus_runs.jsonl"), "a") as fh:
        fh.write(json.dumps(summary) + "\n")
    print(f"\n{len(events)} dropout(s) in {moves_done}/{a.moves} clean moves over {elapsed} s")
    for ev in events:
        print(f"  move {ev['move']} at {ev['t_s']} s: servos {ev['servos']}"
              f"{', back after ' + str(ev['lost_s']) + ' s' if ev.get('recovered') else ', NOT recovered'}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
