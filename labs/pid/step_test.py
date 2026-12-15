"""Step-response test for your shoulder PID (torque lab). Start the lab sim first: ./sim.sh torque

    ./sim.sh "python3 labs/pid/step_test.py --kp 3 --ki 0 --kd 0.1"
    ... --start 20 --target 60      step in degrees (0 = straight up, + = leaning forward)
    ... --i-limit 0.5               passed to your PID as i_limit
    ... --pid-file labs/pid/pid_v2.py   test another version of your controller
    ... --slow 0.2                  5x slow motion, to watch the step in Gazebo (results unchanged)
    ... --start -40 --target 60 --park 0   then return to 0 (home), hold --park-time s, and FREEZE the sim
                                    there so the arm doesn't fall over once your PID stops (next run unfreezes)

1. Hold --start for --hold seconds (your PID gets the arm there and steady).
2. Step the target to --target and record --record seconds (no reset: the integral carries over).
3. Report rise time, overshoot, settling time, steady-state error and torque saturation; save a plot to
   labs/pid/runs/ and a line to labs/pid/runs/runs.csv so you can compare tunings.
The loop runs on every /sim/joint_states message (100 Hz, simulation time), one sample of delay, like a
real digital controller.
"""
import argparse
import csv
import importlib.util
import math
import os
import subprocess
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
U_LIMIT = 1.5          # N.m, matches TORQUE_LIMIT_NM in dofbot_sim/sim_urdf.py
FINGER_OPEN = 0.0275   # m, each finger (gripper fully open)


def load_pid(path):
    spec = importlib.util.spec_from_file_location("user_pid", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.PID


def set_speed(rtf):
    """Run Gazebo at rtf x real time (e.g. 0.2 = slow motion to watch). The test runs on sim time, so results don't change."""
    req = f"max_step_size: 0.001, real_time_factor: {rtf}"
    r = subprocess.run(["gz", "service", "-s", "/world/dofbot_table/set_physics", "--reqtype", "gz.msgs.Physics",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                       capture_output=True, text=True)
    if "true" not in r.stdout:
        print(f"warning: could not set sim speed to {rtf}x ({r.stdout.strip() or r.stderr.strip()})")


def set_paused(paused):
    """Freeze (or unfreeze) Gazebo's physics: a frozen arm stays where it is with no controller running."""
    r = subprocess.run(["gz", "service", "-s", "/world/dofbot_table/control", "--reqtype", "gz.msgs.WorldControl",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", f"pause: {str(paused).lower()}"],
                       capture_output=True, text=True)
    if "true" not in r.stdout:
        print(f"warning: could not {'pause' if paused else 'unpause'} the sim ({r.stdout.strip() or r.stderr.strip()})")


def metrics(t, y, start, target):
    """Classic step metrics on the step phase. Angles in degrees, t in s from the step."""
    S = target - start
    frac = (y - start) / S
    def first(cond):
        idx = np.argmax(cond)
        return t[idx] if cond.any() else math.nan
    rise = first(frac >= 0.9) - first(frac >= 0.1)
    overshoot = max(0.0, (np.max(frac) - 1.0) * 100)
    band = 0.02 * abs(S)
    outside = np.abs(y - target) > band
    settle = 0.0 if not outside.any() else (t[np.where(outside)[0][-1] + 1] if not outside[-1] else math.nan)
    tail = t >= t[-1] - 0.5
    sse = float(np.mean(target - y[tail]))
    return dict(rise_s=rise, overshoot_pct=overshoot, settle_s=settle, ss_error_deg=sse)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kp", type=float, required=True)
    ap.add_argument("--ki", type=float, default=0.0)
    ap.add_argument("--kd", type=float, default=0.0)
    ap.add_argument("--i-limit", type=float, default=0.5)
    ap.add_argument("--start", type=float, default=20.0)
    ap.add_argument("--target", type=float, default=60.0)
    ap.add_argument("--hold", type=float, default=3.0)
    ap.add_argument("--record", type=float, default=4.0)
    ap.add_argument("--park", type=float, default=None, help="after the step, go to this angle (deg), hold, then freeze the sim")
    ap.add_argument("--park-time", type=float, default=3.0)
    ap.add_argument("--slow", type=float, default=1.0, help="sim speed, e.g. 0.2 = 5x slow motion to watch in Gazebo")
    ap.add_argument("--pid-file", default=os.path.join(HERE, "pid.py"))
    a = ap.parse_args()

    pid = load_pid(a.pid_file)(a.kp, a.ki, a.kd, a.i_limit, U_LIMIT)
    rclpy.init()
    node = rclpy.create_node("pid_step_test")
    tau_pub = node.create_publisher(Float64MultiArray, "/shoulder_effort_controller/commands", 10)
    hold_pub = node.create_publisher(Float64MultiArray, "/hold_controller/commands", 10)
    log, state = [], {"t0": None, "prev": None}
    end_step = a.hold + a.record
    end_all = end_step + (a.park_time if a.park is not None else 0.0)
    set_paused(False)   # a previous --park run leaves the sim frozen

    def on_state(m):
        if "joint2" not in m.name:
            return
        i = m.name.index("joint2")
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if state["t0"] is None:
            state["t0"] = ts
        t = ts - state["t0"]
        dt = 0.01 if state["prev"] is None else max(1e-4, ts - state["prev"])
        state["prev"] = ts
        tgt = math.radians(a.start if t < a.hold else a.target if t < end_step or a.park is None else a.park)
        asked = float(pid.update(tgt, m.position[i], m.velocity[i] if m.velocity else 0.0, dt))
        applied = max(-U_LIMIT, min(U_LIMIT, asked)) if math.isfinite(asked) else 0.0
        tau_pub.publish(Float64MultiArray(data=[applied]))
        hold_pub.publish(Float64MultiArray(data=[0.0, 0.0, 0.0, 0.0, FINGER_OPEN, FINGER_OPEN]))
        log.append((t, math.degrees(m.position[i]), math.degrees(tgt), asked, applied))

    # Don't start the clock (or the integral) until the torque topic is connected, or the first
    # commands are dropped while the PID keeps integrating an error the motor never acted on.
    wait0 = time.time()
    while tau_pub.get_subscription_count() == 0 and time.time() - wait0 < 10:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.create_subscription(JointState, "/sim/joint_states", on_state, 50)
    if a.slow != 1.0:
        set_speed(a.slow)
    try:
        wall0 = time.time()
        while (not log or log[-1][0] < end_all) and \
                time.time() - wall0 < 3 * end_all / min(a.slow, 1.0) + 10:
            rclpy.spin_once(node, timeout_sec=0.1)
        if a.park is not None:
            set_paused(True)
            print(f"parked at {log[-1][1]:.1f} deg (asked {a.park:.0f}); sim frozen until the next run")
        else:
            tau_pub.publish(Float64MultiArray(data=[0.0]))
    finally:
        if a.slow != 1.0:
            set_speed(1.0)
    rclpy.shutdown()
    if not log:
        raise SystemExit("no /sim/joint_states: is the torque lab running? (./sim.sh torque)")

    L = np.array(log)
    step = (L[:, 0] >= a.hold) & (L[:, 0] < end_step)
    ts, ys = L[step, 0] - a.hold, L[step, 1]
    m = metrics(ts, ys, a.start, a.target)
    sat = float(np.mean(np.abs(L[step, 3]) > U_LIMIT + 1e-9) * 100)
    held = L[(L[:, 0] > a.hold - 0.5) & (L[:, 0] < a.hold), 1]
    print(f"hold phase : ended at {held.mean():.2f} deg (asked {a.start:.0f})" if len(held) else "hold phase: no data")
    print(f"step {a.start:.0f} -> {a.target:.0f} deg | rise {m['rise_s']:.3f} s | overshoot {m['overshoot_pct']:.1f} % | "
          f"settle(2%) {m['settle_s']:.3f} s | steady-state error {m['ss_error_deg']:+.2f} deg | "
          f"torque saturated {sat:.0f} % of the time")

    os.makedirs(os.path.join(HERE, "runs"), exist_ok=True)
    tag = f"{time.strftime('%m%d-%H%M%S')}_kp{a.kp:g}_ki{a.ki:g}_kd{a.kd:g}"
    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    ax1.plot(L[:, 0], L[:, 2], "k--", lw=1, label="target")
    ax1.plot(L[:, 0], L[:, 1], lw=1.6, label="shoulder angle")
    ax1.axvline(a.hold, color="0.7", lw=0.8)
    ax1.set_ylabel("deg")
    ax1.set_title(f"kp {a.kp:g}  ki {a.ki:g}  kd {a.kd:g} | overshoot {m['overshoot_pct']:.0f}%  "
                  f"settle {m['settle_s']:.2f}s  ss err {m['ss_error_deg']:+.1f} deg")
    ax1.legend(loc="lower right")
    ax2.plot(L[:, 0], L[:, 3], color="0.6", lw=1, label="your PID asked")
    ax2.plot(L[:, 0], L[:, 4], lw=1.4, label="motor gave")
    for s in (-U_LIMIT, U_LIMIT):
        ax2.axhline(s, color="r", lw=0.8, ls=":")
    ax2.set_ylabel("torque (N.m)")
    ax2.set_xlabel("simulation time (s)")
    ax2.legend(loc="lower right")
    fig.tight_layout()
    png = os.path.join(HERE, "runs", tag + ".png")
    fig.savefig(png, dpi=110)
    new = not os.path.exists(os.path.join(HERE, "runs", "runs.csv"))
    with open(os.path.join(HERE, "runs", "runs.csv"), "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["tag", "kp", "ki", "kd", "i_limit", "start", "target", *m.keys(), "saturated_pct"])
        w.writerow([tag, a.kp, a.ki, a.kd, a.i_limit, a.start, a.target, *(round(v, 4) for v in m.values()), round(sat, 1)])
    print(f"plot: labs/pid/runs/{tag}.png")


if __name__ == "__main__":
    main()
