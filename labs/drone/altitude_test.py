"""Altitude step test for your drone controller. Start the drone sim first: ./sim.sh drone (or drone-headless)

    ./sim.sh "python3 labs/drone/altitude_test.py --kp 4 --kd 2"
    ... --start 1 --target 3        heights in metres (ground = 0)
    ... --i-limit 2                 passed to your controller as i_limit (N)
    ... --pid-file labs/drone/altitude_pid_v2.py   test another version of your controller
    ... --slow 0.2                  5x slow motion, to watch it in Gazebo (results unchanged)
    ... --open-loop 15              no controller: a constant thrust in N (checks the plumbing)

1. Reset the world (drone on the ground), take off and hold --start for --hold seconds.
2. Step the target to --target and record --record seconds (no reset: the integral carries over).
3. Freeze the sim, so the drone stays in the air for you to look at (the next run resets it).
4. Report rise time, overshoot, settling time, steady-state error and thrust saturation; save a plot to
   labs/drone/runs/ and a line to labs/drone/runs/runs.csv.
Thrust -> rotor speed: each rotor makes kT * w^2 newtons. The total is shared equally, plus small zero-sum
differences that keep the drone level (level_split); your controller only handles height.
The loop runs on every odometry message (100 Hz, simulation time), one sample of delay.
"""
import argparse
import csv
import importlib.util
import math
import os
import subprocess
import threading
import time

os.environ.setdefault("GZ_PARTITION", "drone_lab")   # must be set before gz.transport loads

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from gz.msgs10.actuators_pb2 import Actuators  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402
from gz.transport13 import Node  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD = "drone_lab"
K_T = 8.54858e-06        # N/(rad/s)^2 per rotor, motorConstant in world.sdf
W_MAX = 800.0            # rad/s, maxRotVelocity in world.sdf
U_MAX = 4 * K_T * W_MAX ** 2   # 21.9 N
MASS, G = 1.52, 9.81
ROTOR_XY = [(0.13, -0.22), (-0.13, 0.20), (0.13, 0.22), (-0.13, -0.20)]   # m, from the X3 model
IXX, IYY = 0.0348, 0.07  # kg m^2
LEVEL_WN = 6.0           # rad/s, bandwidth of the levelling loop below


def load_controller(path):
    spec = importlib.util.spec_from_file_location("user_altitude_pid", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.AltitudePID


def gz_service(service, reqtype, req):
    r = subprocess.run(["gz", "service", "-s", service, "--reqtype", reqtype, "--reptype", "gz.msgs.Boolean",
                       "--timeout", "3000", "--req", req], capture_output=True, text=True)
    if "true" not in r.stdout:
        print(f"warning: {service} {req!r} failed ({r.stdout.strip() or r.stderr.strip()})")


def world_control(req):
    gz_service(f"/world/{WORLD}/control", "gz.msgs.WorldControl", req)


def set_speed(rtf):
    gz_service(f"/world/{WORLD}/set_physics", "gz.msgs.Physics", f"max_step_size: 0.001, real_time_factor: {rtf}")


def world_vz_and_tilt(m):
    """Odometry twist is in the drone's body frame: rotate it into the world to get vertical speed."""
    q = m.pose.orientation
    v = m.twist.linear
    # third row of the rotation matrix from quaternion (x, y, z, w)
    r20 = 2 * (q.x * q.z - q.w * q.y)
    r21 = 2 * (q.y * q.z + q.w * q.x)
    r22 = 1 - 2 * (q.x * q.x + q.y * q.y)
    return r20 * v.x + r21 * v.y + r22 * v.z, math.degrees(math.acos(max(-1.0, min(1.0, r22))))


def level_split(total, m):
    """Per-rotor thrusts (N): `total` shared equally, plus small differences that keep the drone level.

    Four equal rotors have nothing holding them level, so any tiny tilt grows until the drone falls over
    (47 deg after ~10 s, 2026-12-30). This autopilot-style loop fixes that. The differences always sum to zero
    and shrink to fit the rotor limits, so the total is exactly what the height controller asked for.
    """
    q, rate = m.pose.orientation, m.twist.angular    # rates are in the body frame
    r20 = 2 * (q.x * q.z - q.w * q.y)                # about -pitch
    r21 = 2 * (q.y * q.z + q.w * q.x)                # about +roll
    tx = -IXX * (LEVEL_WN ** 2 * r21 + 2 * LEVEL_WN * rate.x)
    ty = -IYY * (-LEVEL_WN ** 2 * r20 + 2 * LEVEL_WN * rate.y)
    sxx = sum(x * x for x, _ in ROTOR_XY)
    syy = sum(y * y for _, y in ROTOR_XY)
    diff = [tx * y / syy - ty * x / sxx for x, y in ROTOR_XY]
    room = min(total, U_MAX - total) / 4
    big = max(abs(d) for d in diff)
    k = min(1.0, room / big) if big > 0 else 0.0
    return [max(0.0, total / 4 + k * d) for d in diff]


def metrics(t, y, start, target):
    S = target - start
    frac = (y - start) / S

    def first(cond):
        idx = np.where(cond)[0]
        return float(t[idx[0]]) if len(idx) else math.nan
    rise = first(frac >= 0.9) - first(frac >= 0.1)
    overshoot = max(0.0, (np.max(frac) - 1.0) * 100)
    band = 0.02 * abs(S)
    outside = np.abs(y - target) > band
    settle = 0.0 if not outside.any() else (t[np.where(outside)[0][-1] + 1] if not outside[-1] else math.nan)
    tail = t >= t[-1] - 1.0
    sse = float(np.mean(target - y[tail]))
    return {"rise_s": rise, "overshoot_pct": overshoot, "settle_s": float(settle), "ss_error_m": sse}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kp", type=float, default=0.0)
    ap.add_argument("--ki", type=float, default=0.0)
    ap.add_argument("--kd", type=float, default=0.0)
    ap.add_argument("--i-limit", type=float, default=2.0)
    ap.add_argument("--start", type=float, default=1.0)
    ap.add_argument("--target", type=float, default=3.0)
    ap.add_argument("--hold", type=float, default=5.0)
    ap.add_argument("--record", type=float, default=6.0)
    ap.add_argument("--slow", type=float, default=1.0, help="sim speed, e.g. 0.2 = 5x slow motion")
    ap.add_argument("--open-loop", type=float, default=None, help="constant thrust in N instead of your controller")
    ap.add_argument("--pid-file", default=os.path.join(HERE, "altitude_pid.py"))
    ap.add_argument("--payload", type=float, default=0.0,
                    help="kg on board, for the plot only (your controller is not told); load it with ./sim.sh drone KG")
    a = ap.parse_args()

    ctrl = None if a.open_loop is not None else load_controller(a.pid_file)(a.kp, a.ki, a.kd, a.i_limit, U_MAX)
    node = Node()
    pub = node.advertise("/X3/gazebo/command/motor_speed", Actuators)
    log, state, lock = [], {"t0": None, "prev": None, "max_tilt": 0.0}, threading.Lock()

    def on_odom(m):
        with lock:
            ts = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
            if state["t0"] is None:
                state["t0"] = ts
            t = ts - state["t0"]
            if state["prev"] is not None and ts <= state["prev"]:
                return
            dt = 0.01 if state["prev"] is None else max(1e-4, ts - state["prev"])
            state["prev"] = ts
            z = m.pose.position.z
            vz, tilt = world_vz_and_tilt(m)
            state["max_tilt"] = max(state["max_tilt"], tilt)
            tgt = a.start if t < a.hold else a.target
            asked = a.open_loop if ctrl is None else float(ctrl.update(tgt, z, vz, dt))
            given = max(0.0, min(U_MAX, asked)) if math.isfinite(asked) else 0.0
            msg = Actuators()
            msg.velocity.extend([math.sqrt(f / K_T) for f in level_split(given, m)])
            pub.publish(msg)
            log.append((t, z, tgt, asked, given))

    world_control("reset: {all: true}")       # drone back on the ground, sim running
    world_control("pause: false")
    stop = Actuators()
    stop.velocity.extend([0.0] * 4)
    pub.publish(stop)
    if a.slow != 1.0:
        set_speed(a.slow)
    time.sleep(0.5)
    node.subscribe(Odometry, "/model/x3/odometry", on_odom)
    end_all = a.hold + a.record
    wall0 = time.time()
    try:
        while time.time() - wall0 < 3 * end_all / min(a.slow, 1.0) + 10:
            with lock:
                if log and log[-1][0] >= end_all:
                    break
            time.sleep(0.05)
        world_control("pause: true")
    finally:
        node.unsubscribe("/model/x3/odometry")
        if a.slow != 1.0:
            set_speed(1.0)
    if not log:
        raise SystemExit("no /model/x3/odometry: is the drone lab running? (./sim.sh drone)")

    L = np.array(log)
    step = L[:, 0] >= a.hold
    ts, ys = L[step, 0] - a.hold, L[step, 1]
    m = metrics(ts, ys, a.start, a.target)
    sat = float(np.mean((L[step, 3] > U_MAX + 1e-9) | (L[step, 3] < -1e-9)) * 100)
    held = L[(L[:, 0] > a.hold - 0.5) & ~step, 1]
    print(f"frozen at {L[-1, 1]:.2f} m (the next run resets the world)")
    print(f"hold phase : ended at {held.mean():.3f} m (asked {a.start:g})" if len(held) else "hold phase: no data")
    print(f"max tilt {state['max_tilt']:.2f} deg")
    print(f"step {a.start:g} -> {a.target:g} m | rise {m['rise_s']:.3f} s | overshoot {m['overshoot_pct']:.1f} % | "
          f"settle(2%) {m['settle_s']:.3f} s | steady-state error {m['ss_error_m']:+.3f} m | "
          f"thrust saturated {sat:.0f} % of the time")
    if state["max_tilt"] > 5:
        print(f"warning: the drone tilted up to {state['max_tilt']:.0f} deg, so height results are suspect")

    os.makedirs(os.path.join(HERE, "runs"), exist_ok=True)
    label = f"open{a.open_loop:g}N" if ctrl is None else f"kp{a.kp:g}_ki{a.ki:g}_kd{a.kd:g}"
    if a.payload:
        label += f"_load{a.payload:g}kg"
    tag = f"{time.strftime('%m%d-%H%M%S')}_{label}"
    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    ax1.plot(L[:, 0], L[:, 2], "k--", lw=1, label="target")
    ax1.plot(L[:, 0], L[:, 1], lw=1.6, label="height")
    ax1.axvline(a.hold, color="0.7", lw=0.8)
    ax1.set_ylabel("m")
    ax1.set_title(f"{label} | overshoot {m['overshoot_pct']:.0f}%  settle {m['settle_s']:.2f}s  "
                  f"ss err {m['ss_error_m']:+.3f} m")
    ax1.legend(loc="lower right")
    ax2.plot(L[:, 0], L[:, 3], color="0.6", lw=1, label="your controller asked")
    ax2.plot(L[:, 0], L[:, 4], lw=1.4, label="rotors gave")
    ax2.axhline((MASS + a.payload) * G, color="g", lw=0.8, ls="--", label="m·g")
    for s in (0.0, U_MAX):
        ax2.axhline(s, color="r", lw=0.8, ls=":")
    ax2.set_ylabel("thrust (N)")
    ax2.set_xlabel("simulation time (s)")
    ax2.legend(loc="lower right")
    fig.tight_layout()
    png = os.path.join(HERE, "runs", tag + ".png")
    fig.savefig(png, dpi=110)
    path = os.path.join(HERE, "runs", "runs.csv")
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["tag", "kp", "ki", "kd", "i_limit", "start", "target", *m.keys(), "saturated_pct"])
        w.writerow([tag, a.kp, a.ki, a.kd, a.i_limit, a.start, a.target, *(round(v, 4) for v in m.values()),
                    round(sat, 1)])
    print(f"plot: labs/drone/runs/{tag}.png")


if __name__ == "__main__":
    main()
