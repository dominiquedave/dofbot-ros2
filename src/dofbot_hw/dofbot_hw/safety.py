"""Command safety rules for a networked arm (plan section 6). No ROS, no I2C: unit-testable.

All angles are servo degrees keyed by servo id.
"""
from dataclasses import dataclass, field


@dataclass
class SafetyConfig:
    limits: dict = field(default_factory=lambda: {
        1: (5.0, 175.0), 2: (5.0, 175.0), 3: (5.0, 175.0),
        4: (5.0, 175.0), 5: (5.0, 265.0), 6: (30.0, 180.0)})
    max_step_deg: float = 20.0     # reject any jump larger than this from where the joint is
    max_speed_deg_s: float = 60.0  # sets the move time the board interpolates over
    min_move_ms: int = 300
    max_rate_hz: float = 20.0      # commands arriving faster than this are dropped
    watchdog_s: float = 0.3        # Phase 1: Wi-Fi p99 53 ms, max 120 ms
    rearm_after_s: float = 2.0     # silences longer than this need an explicit re-arm


class SafetyFilter:
    def __init__(self, cfg: SafetyConfig):
        self.cfg = cfg
        self.estopped = False
        self.last_accept_t = None
        self.watchdog_tripped = True   # nothing is streaming at start-up
        self.last_rx_t = None          # last command received, accepted or not
        self.armed = False             # start-up counts as a long silence

    def rearm(self, now):
        """A person asked to move. Starts a fresh silence clock so the next command is in time."""
        if self.estopped:
            return False, "e-stop latched: clear it first"
        self.armed = True
        self.last_rx_t = now
        return True, "armed"

    def disarm_expired(self, now):
        """True exactly once: the moment a silence outlasts rearm_after_s.

        Short drops (Wi-Fi jitter) resume on their own. After a long one the laptop may
        be chasing a goal nobody watched it pick, so a person has to re-arm.
        """
        if self.armed and self.last_rx_t is not None and now - self.last_rx_t > self.cfg.rearm_after_s:
            self.armed = False
            return True
        return False

    def check(self, targets, now, measured, last_target):
        """Validate one command.

        targets:     {servo_id: deg} requested
        measured:    {servo_id: deg or None} latest readback
        last_target: {servo_id: deg} last accepted target, fallback when readback is missing
        Returns (moves, reason). moves is {servo_id: (deg, time_ms)}, or None if rejected.
        """
        if self.estopped:
            return None, "e-stop latched"
        self.disarm_expired(now)       # don't rely on the driver's timer having run yet
        self.last_rx_t = now
        if not self.armed:
            return None, "disarmed after a long silence: call /arm_enable"
        if self.last_accept_t is not None and now - self.last_accept_t < 1.0 / self.cfg.max_rate_hz:
            return None, "rate limit"
        moves = {}
        for sid, deg in targets.items():
            lo, hi = self.cfg.limits[sid]
            deg = min(max(deg, lo), hi)                       # clamp (TODO safety rule 1)
            ref = measured.get(sid)
            if ref is None:
                ref = last_target.get(sid)
            if ref is None:
                return None, f"servo {sid}: position unknown, refusing to move blind"
            step = abs(deg - ref)
            if step > self.cfg.max_step_deg:
                return None, f"servo {sid}: step {step:.1f} deg > max {self.cfg.max_step_deg}"
            ms = max(self.cfg.min_move_ms, int(1000 * step / self.cfg.max_speed_deg_s))
            moves[sid] = (deg, ms)
        self.last_accept_t = now
        self.watchdog_tripped = False
        return moves, "ok"

    def watchdog_expired(self, now):
        """True exactly once per silence: the moment commands have stopped for watchdog_s."""
        if self.watchdog_tripped or self.last_accept_t is None:
            return False
        if now - self.last_accept_t > self.cfg.watchdog_s:
            self.watchdog_tripped = True
            return True
        return False


class GripGuard:
    """Stops the gripper servo stalling on an object (it buzzes and heats; 2026-11-17 a 160 deg command
    on a cube stuck at 145.5 rattled the arm). Higher servo degrees = more closed.

    Stall = the commanded target is more than stall_deg past the readback, the readback has moved
    less than still_deg between two reads, and the target has been unchanged for settle_s. On a stall
    the gripper is re-commanded to readback + hold_margin_deg (holds the object, no fight), and that
    angle becomes a cap: later commands that close further are clamped to it, so a client streaming
    the old target can't restart the stall. Any command that opens past the cap - release_deg clears it.
    """

    def __init__(self, stall_deg=4.0, still_deg=1.0, settle_s=0.4, hold_margin_deg=2.0, release_deg=8.0):
        self.stall_deg, self.still_deg, self.settle_s = stall_deg, still_deg, settle_s
        self.hold_margin_deg, self.release_deg = hold_margin_deg, release_deg
        self.cap = None
        self.target = None
        self.target_t = None
        self.prev_read = None

    def filter_command(self, deg, now):
        """Clamp an incoming gripper target to the cap. Returns the target to use."""
        if self.cap is not None:
            if deg < self.cap - self.release_deg:
                self.cap = None                # opening: the object is being released
            elif deg > self.cap:
                deg = self.cap
        if self.target is None or abs(deg - self.target) > 0.5:
            self.target, self.target_t = deg, now
        return deg

    def on_read(self, deg, now):
        """Feed a gripper readback. Returns a new hold target when a stall is detected, else None."""
        prev, self.prev_read = self.prev_read, deg
        if self.target is None or prev is None or self.cap is not None:
            return None
        stalled = (self.target - deg > self.stall_deg and abs(deg - prev) < self.still_deg
                   and now - self.target_t >= self.settle_s)
        if not stalled:
            return None
        self.cap = deg + self.hold_margin_deg
        self.target, self.target_t = self.cap, now
        return self.cap
