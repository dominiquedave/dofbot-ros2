"""Pan/tilt visual servoing, ported from the ROS1 tracker's TrackingController. No ROS: unit-tested.

The ROS1 controller set an ABSOLUTE angle, pan = 90 - gain * error. The camera rides on the arm,
so as the arm turned toward the object the error shrank and the command slid back toward 90: it
settled part-way with the object still off-centre. Here each update ADDS to the current target
(integral action), so it keeps turning until the error is inside the deadzone.
"""
from dataclasses import dataclass


@dataclass
class FollowConfig:
    width: int = 640
    height: int = 480
    deg_per_px: float = 0.09      # ~58 deg horizontal field of view / 640 px (measure it, see LAB-NOTES)
    gain: float = 0.4             # fraction of the angular error corrected per update
    deadzone_px: float = 20.0     # ROS1 value; stops fidgeting when centred
    max_step_deg: float = 4.0     # per update; the Pi still rejects > 20 deg from measured
    smoothing_alpha: float = 0.5  # EMA on the pixel position (ROS1 used 0.3 at 5 Hz)
    pan_sign: float = 1.0         # +1 or -1: which way the joint must turn for +x error
    tilt_sign: float = 1.0
    pan_limits: tuple = (5.0, 175.0)
    tilt_limits: tuple = (5.0, 175.0)
    resync_deg: float = 8.0       # target further than this from measured = we were ignored; restart from measured


class Follower:
    def __init__(self, cfg: FollowConfig):
        self.cfg = cfg
        self.fx = self.fy = None      # smoothed pixel position
        self.target = None            # (pan_deg, tilt_deg) we last asked for

    def lost(self):
        """Target out of view: forget the smoothing so re-acquiring doesn't jump."""
        self.fx = self.fy = None

    def update(self, x, y, measured):
        """One control step. measured = (pan_deg, tilt_deg) readback. Returns the new target."""
        c = self.cfg
        a = c.smoothing_alpha
        self.fx = x if self.fx is None else a * x + (1 - a) * self.fx
        self.fy = y if self.fy is None else a * y + (1 - a) * self.fy
        # Integrate from our own last target (readback lags and is quantised), unless the arm
        # clearly didn't follow it (disarmed, e-stopped, rejected): then start again from reality.
        base = self.target
        if base is None or max(abs(base[0] - measured[0]), abs(base[1] - measured[1])) > c.resync_deg:
            base = measured
        ex, ey = self.fx - c.width / 2, self.fy - c.height / 2
        if abs(ex) < c.deadzone_px and abs(ey) < c.deadzone_px:
            self.target = base
            return base

        def step(err_px, sign):
            return max(-c.max_step_deg, min(c.max_step_deg, sign * c.gain * err_px * c.deg_per_px))

        pan = min(max(base[0] + step(ex, c.pan_sign), c.pan_limits[0]), c.pan_limits[1])
        tilt = min(max(base[1] + step(ey, c.tilt_sign), c.tilt_limits[0]), c.tilt_limits[1])
        self.target = (pan, tilt)
        return self.target
