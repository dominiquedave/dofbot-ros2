"""Fit FK error models to the table touches in shots/touch_log.jsonl (unit 7/8 FK height diagnosis).
Prints each model's fit rms and leave-one-out rms (mm). Readbacks after the 'verification' marker had the
driver's servo-4 offset (-7.5) applied, so it is undone here to fit raw servo readings."""
import json, math, os, sys
import numpy as np
from scipy.optimize import least_squares
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../src/dofbot_kinematics"))
from dofbot_kinematics import kinematics as K

L = [json.loads(l) for l in open(f"{HERE}/shots/touch_log.jsonl")]
mk = [k for k, r in enumerate(L) if "marker" in r]
raw = []
for k, r in enumerate(L):
    if "servos_deg" not in r or 5 <= k < mk[0]:          # index 5..: bus-dropout corrupted run
        continue
    s = list(r["servos_deg"][:5])
    if k > mk[1]:
        s[3] += 7.5
    raw.append(s)
Q0 = np.radians(np.array(raw) - 90)
n = len(Q0)


def lever(q):
    e = K.L2 * math.sin(q[1]); w = e + K.L3 * math.sin(q[1] + q[2]); t = w + K.LINK_A * math.sin(q[1] + q[2] + q[3])
    return [t / 2, (t - e) / 2, (t - w) / 2]


def zs(p, kind, idx):
    out = []
    for q in Q0[idx]:
        q = q.copy(); l = lever(q); x, y, _ = K.fk(q)[:3, 3]
        if kind == "off4": q[3] += p[0]
        if kind == "off34": q[2] += p[0]; q[3] += p[1]
        if kind == "off234": q[1] += p[0]; q[2] += p[1]; q[3] += p[2]
        if kind == "sag": q[1] += p[0] * l[0]; q[2] += p[0] * l[1]; q[3] += p[0] * l[2]
        if kind == "sag_off4": q[1] += p[0] * l[0]; q[2] += p[0] * l[1]; q[3] += p[0] * l[2] + p[1]
        if kind == "sag3": q[1] += p[0] * l[0]; q[2] += p[1] * l[1]; q[3] += p[2] * l[2]
        z = K.fk(q)[2, 3] * 1000
        if kind == "bias": z -= p[0]
        if kind == "plane": z -= p[0] + p[1] * x + p[2] * y
        out.append(z)
    return np.array(out)


A = np.arange(n)
print("n =", n, " raw FK z at contact:", zs([], "none", A).round(1))
for kind, k in [("bias", 1), ("plane", 3), ("off4", 1), ("off34", 2), ("sag", 1), ("sag_off4", 2), ("off234", 3), ("sag3", 3)]:
    r = least_squares(lambda p: zs(p, kind, A), np.zeros(k))
    cv = [zs(least_squares(lambda p: zs(p, kind, np.delete(A, j)), np.zeros(k)).x, kind, [j])[0] for j in range(n)]
    shown = r.x if kind in ("bias", "plane") else np.degrees(r.x)
    print(f"{kind:9s} fit {np.sqrt(np.mean(r.fun ** 2)):4.1f}  leave-one-out {np.sqrt(np.mean(np.square(cv))):4.1f}  params {np.round(shown, 2)}")
