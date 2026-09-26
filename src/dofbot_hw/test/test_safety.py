from dofbot_hw.safety import SafetyConfig, SafetyFilter
from dofbot_hw.servo_bus import deg_to_raw, raw_to_deg, deg_to_rad, rad_to_deg

HOME = {sid: 90.0 for sid in range(1, 7)}


def test_small_step_accepted_with_speed_limited_time():
    f = SafetyFilter(SafetyConfig())
    moves, reason = f.check({1: 100.0}, 0.0, HOME, {})
    assert reason == "ok" and moves == {1: (100.0, 300)}   # 10 deg at 60 deg/s = 167 ms -> min 300


def test_big_jump_rejected():
    f = SafetyFilter(SafetyConfig())
    moves, reason = f.check({2: 150.0}, 0.0, HOME, {})
    assert moves is None and "step" in reason


def test_clamped_before_step_check():
    f = SafetyFilter(SafetyConfig())
    moves, _ = f.check({1: 0.0}, 0.0, {1: 10.0}, {})
    assert moves[1][0] == 5.0                               # clamped to lower limit


def test_unknown_position_refuses():
    f = SafetyFilter(SafetyConfig())
    moves, reason = f.check({3: 90.0}, 0.0, {}, {})
    assert moves is None and "unknown" in reason


def test_rate_limit_and_estop():
    f = SafetyFilter(SafetyConfig())
    assert f.check({1: 91.0}, 0.00, HOME, {})[0]
    assert f.check({1: 92.0}, 0.01, HOME, {})[1] == "rate limit"
    f.estopped = True
    assert f.check({1: 92.0}, 1.0, HOME, {})[1] == "e-stop latched"


def test_watchdog_fires_once_per_silence():
    f = SafetyFilter(SafetyConfig())
    assert not f.watchdog_expired(10.0)                     # never commanded
    f.check({1: 91.0}, 0.0, HOME, {})
    assert not f.watchdog_expired(0.2)
    assert f.watchdog_expired(0.35)
    assert not f.watchdog_expired(0.5)                      # already tripped
    f.check({1: 92.0}, 1.0, HOME, {})
    assert f.watchdog_expired(1.4)


def test_conversions_round_trip_and_match_vendor():
    assert deg_to_raw(1, 90) == 2000 and deg_to_raw(2, 0) == 3100   # servo 2 reversed
    assert deg_to_raw(5, 90) == 1487
    for sid in range(1, 7):
        for deg in (0, 45, 90, 135, 180):
            assert abs(raw_to_deg(sid, deg_to_raw(sid, deg)) - deg) < 0.2
    assert raw_to_deg(6, 3142) == 180.0                     # parked gripper clamps, not None
    assert raw_to_deg(1, 0) is None
    assert abs(rad_to_deg(deg_to_rad(37.0)) - 37.0) < 1e-9
