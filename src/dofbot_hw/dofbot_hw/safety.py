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


class SafetyFilter:
    def __init__(self, cfg: SafetyConfig):
        self.cfg = cfg
        self.estopped = False
        self.last_accept_t = None
        self.watchdog_tripped = True   # nothing is streaming at start-up

    def check(self, targets, now, measured, last_target):
        """Validate one command.

        targets:     {servo_id: deg} requested
        measured:    {servo_id: deg or None} latest readback
        last_target: {servo_id: deg} last accepted target, fallback when readback is missing
        Returns (moves, reason). moves is {servo_id: (deg, time_ms)}, or None if rejected.
        """
        if self.estopped:
            return None, "e-stop latched"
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
