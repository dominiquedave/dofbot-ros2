"""YOUR altitude controller for the X3 quadcopter (drone lab). altitude_test.py calls update() at 100 Hz.

The drone:  mass 1.52 kg (body 1.5 + four 5 g rotors), g = 9.81 m/s^2.
            Four rotors, all given the same speed, so the thrust is straight up along the body
            (the drone stays level; this lab is height only).
            Thrust is limited to 0 .. 21.9 N: rotors can't push DOWN, and they top out at 800 rad/s.
            The rotors also lag a little: they need ~12 ms to speed up and ~25 ms to slow down.
Your job:   return the TOTAL thrust in newtons that the four rotors should make together.
            z is height above the ground (m), up is +. vz is vertical speed (m/s), up is +.
"""


class AltitudePID:
    def __init__(self, kp, ki, kd, i_limit, u_max):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit = i_limit      # N: the most thrust the integral term may contribute
        self.u_max = u_max          # N: the most thrust the rotors can give (21.9)
        self.integral = 0.0

    def update(self, target, z, vz, dt):
        """Return the total thrust (N) to hold the drone at height `target` (m)."""
        # TODO: your control law (and the feedforward you worked out).
        return 0.0
