# PID torque lab: review notes (Dec 3-12, 2026)

What we did, what you predicted, what happened, and why. Read the "Try first" questions at the end
cold, answer them out loud or on paper, then open the answers.

## The setup
- **Plant:** the DOFBOT shoulder (joint2) in Gazebo, driven by raw torque (`./sim.sh torque`). The motor caps out at **±1.5 N·m**.
- **Convention:** angle 0 = straight up, + = leaning forward. Gravity pulls the arm further from vertical.
- **Harness:** `step_test.py` holds a start angle, steps the target, calls your `PID.update()` at 100 Hz, and plots angle and torque ("asked" vs "motor gave").
- **Your job:** `update(target, angle, velocity, dt)` returns a torque. That's the whole controller.

## 1. P only: a spring
`torque = kp * (target - angle)`
- **Result (kp 4):** it rings ±15° and never settles. A spring with no damping just keeps swinging.
- **Your bugs on the way, and the lesson:** you first wrote `kp * angle`, then `kp * target`. P must act on the **error**, because torque should be zero only when the arm is at the target.

## 2. PD: add a damper
`torque = kp * error - kd * velocity`
- **Your answer:** D is "a damper, it needs the velocity". Right.
- **Prediction:** "no sag, because we include target − angle". **Wrong.**
- **Result (kp 4, kd 0.3, step 20° → 60°):** the ringing stopped, but the arm settled at 71.4°, **11.4° past the target**.
- **Why:** to hold the arm against gravity, the motor needs torque (about 0.8 N·m at 60°). P only makes torque when there's error, so the arm has to sit off-target until `kp * error` equals the holding torque. The sag is **holding torque / kp**: 0.8 / 4 = 0.2 rad ≈ 11.5°, matching the measured 11.4°. At rest, D is zero (no velocity), so it can't help.
- **Fixes for the sag:** raise kp (it shrinks, but too much kp goes unstable), add an integral, or add gravity feedforward.

## 3. PID: the integral remembers
```python
self.integral += error * dt
return kp*error - kd*velocity + ki*self.integral
```
- **What I does:** it keeps adding up error over time, so it grows until the error is zero. It ends up **storing the holding torque**, so P no longer has to.
- **Your bugs:**
  - `integral` as a local variable, which reset every call: it must be `self.integral`, set to 0 in `reset()`.
  - `=` instead of `+=`.
- **Your prediction:** "it'll go past the target and have to adjust". **Right.**
- **Result (kp 4, ki 2, kd 0.3, step 20° → 60°):** peak around 74°, then a **slow ~4 s creep** back. Steady-state error dropped from 11.4° to about 1.5°.
- **Why the creep is slow:** the integral drains at `error * dt`, and near the target the error is small, so it drains slowly.

## 4. Windup and anti-windup (Dec 12)
- **Windup:** while the motor is saturated, extra demand buys nothing, but the integral keeps accumulating anyway. Afterwards it has to unwind, which shows up as overshoot.
- **Your prediction for a big step (−40° → 60°):** "overshoot from the integral's excess force". Right in direction.
- **Result:** peak around 90° (the end stop), **5.4 s** to settle.
- **Your plan:** cap the integral's contribution with `i_limit`. Too small, and it can't hold the arm. Both halves were right; the 0.5 cap left a 4° sag.
- **Lesson 1: cap the stored state, not just the output.** Clamping only `i_term` did nothing (still 30% overshoot): `self.integral` kept growing behind the cap, and `i_term` stayed pinned until it unwound. The fix you wrote:
  ```python
  if self.ki != 0:
      self.integral = max(-self.i_limit/self.ki, min(self.integral, self.i_limit/self.ki))
  ```
  The `ki != 0` guard avoids divide-by-zero on PD runs. Mnemonic for clamping: `max(LOW, min(x, HIGH))`. The low bound goes in the outer `max`. With the bounds swapped, it always returns the same number.
- **Lesson 2: this overshoot was mostly not windup.** The motor was saturated for only 0.3 s. The bigger cause is the **stale integral**:
  - holding at −40° needed **+0.6 N·m**, and the integral had learned it;
  - at 60° the arm needs **−0.8 N·m**;
  - so the integral arrived pushing the wrong way. No cap fixes that, because the old value was correct for the old position.

| run (−40° → 60°, kp 4, kd 0.3) | peak | settles |
|---|---|---|
| PD only | ~75° | never, 11° sag |
| PID, no cap | ~90° | 5.4 s |
| PID, stored-integral cap 1.0 | ~90° | 5.1 s |
| PID, cap 0.3 | ~81° | never, 7° sag |

## 5. Next: gravity feedforward (your idea)
The holding torque depends on the angle. A model can supply it immediately at every angle, so the integral only has to clean up small model errors. Data to fit: **+0.6 N·m at −40°, −0.8 N·m at 60°**.

## Try first (answers below)
1. A PD controller with kp = 5 holds an arm that needs 1.0 N·m against gravity. How far does it sag, and why can't kd fix it?
2. Why does adding I remove the sag, and what two costs come with it?
3. You clamp `ki * integral` at the output, but the step still overshoots exactly as before. Why?
4. Name a case where an anti-windup cap can't prevent overshoot from the integral.
5. What does `max(0.95, min(x, 0.8))` return for any x, and why?

<details><summary>Answers</summary>

1. sag = 1.0 / 5 = 0.2 rad ≈ 11.5°. kd multiplies velocity, which is zero once the arm is at rest.
2. It accumulates error until the error is zero, so it ends up providing the holding torque by itself. The costs: overshoot (it keeps pushing until the error changes sign), and windup / slow unwinding (it drains at error × dt).
3. The stored `self.integral` keeps growing behind the cap. The output stays pinned at the cap until the integral unwinds back below it.
4. When the stored value was correct for the old pose but has the wrong sign for the new one, like +0.6 at −40° against −0.8 needed at 60°. It's stale, not wound up.
5. Always 0.95: the inner `min` gives at most 0.8, and the outer `max` with 0.95 then always picks 0.95. Correct form: `max(LOW, min(x, HIGH))`.
</details>
