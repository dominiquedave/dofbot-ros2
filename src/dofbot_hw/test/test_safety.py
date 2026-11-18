from dofbot_hw.safety import SafetyConfig, SafetyFilter
from dofbot_hw.servo_bus import deg_to_raw, raw_to_deg, deg_to_rad, rad_to_deg

HOME = {sid: 90.0 for sid in range(1, 7)}


def armed_filter(now=0.0):
    f = SafetyFilter(SafetyConfig())
    f.rearm(now)
    return f


def test_small_step_accepted_with_speed_limited_time():
    f = armed_filter()
    moves, reason = f.check({1: 100.0}, 0.0, HOME, {})
    assert reason == "ok" and moves == {1: (100.0, 300)}   # 10 deg at 60 deg/s = 167 ms -> min 300


def test_big_jump_rejected():
    f = armed_filter()
    moves, reason = f.check({2: 150.0}, 0.0, HOME, {})
    assert moves is None and "step" in reason


def test_clamped_before_step_check():
    f = armed_filter()
    moves, _ = f.check({1: 0.0}, 0.0, {1: 10.0}, {})
    assert moves[1][0] == 5.0                               # clamped to lower limit


def test_unknown_position_refuses():
    f = armed_filter()
    moves, reason = f.check({3: 90.0}, 0.0, {}, {})
    assert moves is None and "unknown" in reason


def test_rate_limit_and_estop():
    f = armed_filter()
    assert f.check({1: 91.0}, 0.00, HOME, {})[0]
    assert f.check({1: 92.0}, 0.01, HOME, {})[1] == "rate limit"
    f.estopped = True
    assert f.check({1: 92.0}, 1.0, HOME, {})[1] == "e-stop latched"


def test_watchdog_fires_once_per_silence():
    f = armed_filter()
    assert not f.watchdog_expired(10.0)                     # never commanded
    f.check({1: 91.0}, 0.0, HOME, {})
    assert not f.watchdog_expired(0.2)
    assert f.watchdog_expired(0.35)
    assert not f.watchdog_expired(0.5)                      # already tripped
    f.check({1: 92.0}, 1.0, HOME, {})
    assert f.watchdog_expired(1.4)


def test_starts_disarmed():
    f = SafetyFilter(SafetyConfig())
    moves, reason = f.check({1: 91.0}, 0.0, HOME, {})
    assert moves is None and "arm_enable" in reason


def test_short_outage_resumes_on_its_own():
    f = armed_filter()
    f.check({1: 91.0}, 0.0, HOME, {})
    assert f.watchdog_expired(0.35)                         # holding
    assert not f.disarm_expired(1.9)
    assert f.check({1: 92.0}, 1.9, HOME, {})[1] == "ok"     # 1.9 s drop: no re-arm needed


def test_long_outage_needs_rearm():
    f = armed_filter()
    f.check({1: 91.0}, 0.0, HOME, {})
    assert f.disarm_expired(2.1)
    assert not f.disarm_expired(2.2)                        # fires once
    moves, reason = f.check({1: 92.0}, 2.5, HOME, {})
    assert moves is None and "arm_enable" in reason
    assert f.rearm(10.0) == (True, "armed")                 # a person re-arms much later...
    assert f.check({1: 92.0}, 10.5, HOME, {})[1] == "ok"    # ...and the silence clock restarted


def test_long_outage_caught_even_if_timer_never_ran():
    f = armed_filter()
    f.check({1: 91.0}, 0.0, HOME, {})
    assert "arm_enable" in f.check({1: 92.0}, 3.0, HOME, {})[1]


def test_rejected_commands_still_prove_the_link_is_up():
    f = armed_filter()
    f.check({1: 91.0}, 0.0, HOME, {})
    for t in (0.5, 1.0, 1.5, 2.0, 2.5):                     # stream alive, every target too far
        assert "step" in f.check({1: 150.0}, t, HOME, {})[1]
    assert f.check({1: 92.0}, 3.0, HOME, {})[1] == "ok"


def test_rearm_refused_while_estopped():
    f = armed_filter()
    f.estopped = True
    assert f.rearm(1.0)[0] is False


def test_conversions_round_trip_and_match_vendor():
    assert deg_to_raw(1, 90) == 2000 and deg_to_raw(2, 0) == 3100   # servo 2 reversed
    assert deg_to_raw(5, 90) == 1487
    for sid in range(1, 7):
        for deg in (0, 45, 90, 135, 180):
            assert abs(raw_to_deg(sid, deg_to_raw(sid, deg)) - deg) < 0.2
    assert raw_to_deg(6, 3142) == 180.0                     # parked gripper clamps, not None
    assert raw_to_deg(1, 0) is None
    assert abs(rad_to_deg(deg_to_rad(37.0)) - 37.0) < 1e-9


# ---- GripGuard -------------------------------------------------------------
from dofbot_hw.safety import GripGuard  # noqa: E402


def _close_on_cube(g, target, stuck_at, t0=0.0):
    """Command `target`, then readbacks that climb and stop at `stuck_at`. Returns the hold, if any."""
    g.filter_command(target, t0)
    hold = None
    for k, deg in enumerate([100, 120, 140, stuck_at, stuck_at, stuck_at, stuck_at]):
        hold = g.on_read(deg, t0 + 0.2 * (k + 1)) or hold
    return hold


def test_grip_stall_holds_just_past_contact():
    g = GripGuard()
    assert _close_on_cube(g, 160, 145.5) == 147.5


def test_grip_free_close_is_not_a_stall():
    g = GripGuard()
    g.filter_command(135, 0.0)
    assert all(g.on_read(d, 0.2 * k) is None for k, d in enumerate([100, 120, 134.4, 134.6, 134.4], 1))


def test_grip_cap_clamps_a_streamed_old_target():
    g = GripGuard()
    _close_on_cube(g, 160, 145.5)
    assert g.filter_command(160, 5.0) == 147.5          # the client keeps streaming 160
    assert g.on_read(145.5, 5.2) is None                # no repeated stall handling


def test_grip_opening_releases_the_cap():
    g = GripGuard()
    _close_on_cube(g, 160, 145.5)
    assert g.filter_command(30, 6.0) == 30
    assert g.cap is None
    assert g.filter_command(170, 7.0) == 170            # free to close again (a new object)


def test_grip_moving_slowly_toward_target_is_not_a_stall():
    g = GripGuard()
    g.filter_command(160, 0.0)
    assert g.on_read(100, 0.5) is None
    assert g.on_read(110, 0.7) is None                  # still moving > still_deg per read
