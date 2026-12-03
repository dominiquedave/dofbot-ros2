"""Your PID controller for the DOFBOT shoulder (torque lab). step_test.py calls this at 100 Hz.

Conventions (sim, joint2):
  angle, target  radians. 0 = arm straight up, positive = leaning forward (gravity pulls it further forward).
  velocity       rad/s, measured by the simulator (so you don't have to differentiate a noisy angle).
  dt             seconds since the previous call (~0.01; can vary a little).
  return value   torque in N.m. Positive torque increases the angle (tips the arm further forward).
  u_limit        the motor can only deliver +-u_limit (1.5 N.m); anything beyond is clipped by the hardware.
  i_limit        your anti-windup budget for the integral term, if you use one (same units as you choose).

Design choices are yours: what state to keep, derivative on the error or on the measurement, how to stop
windup, whether to clip the output yourself. step_test.py prints what you ask for vs what the motor gave.
"""


class PID:
    def __init__(self, kp, ki, kd, i_limit, u_limit):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit, self.u_limit = i_limit, u_limit
        self.reset()

    def reset(self):
        """Clear whatever memory the controller keeps between calls."""
        # YOUR CODE

    def update(self, target, angle, velocity, dt):
        """Return the shoulder torque (N.m) for this tick."""
        # YOUR CODE (about 10 lines)
        raise NotImplementedError("write PID.update in labs/pid/pid.py")
