from dofbot_apps.follow import FollowConfig, Follower


def sim(cfg, obj_deg, start=(90.0, 90.0), steps=40):
    """A pan/tilt camera looking at an object fixed at obj_deg (angles where it would be centred)."""
    f, arm = Follower(cfg), start
    for _ in range(steps):
        # pixel position of the object given where the arm points (sign convention = +1)
        x = cfg.width / 2 + (obj_deg[0] - arm[0]) / cfg.deg_per_px
        y = cfg.height / 2 + (obj_deg[1] - arm[1]) / cfg.deg_per_px
        arm = f.update(x, y, arm)
    return arm


def test_converges_on_the_object_unlike_the_absolute_ros1_law():
    cfg = FollowConfig(smoothing_alpha=1.0)
    pan, tilt = sim(cfg, (110.0, 80.0))
    tol = cfg.deadzone_px * cfg.deg_per_px
    assert abs(pan - 110.0) <= tol and abs(tilt - 80.0) <= tol


def test_step_is_capped():
    cfg = FollowConfig(smoothing_alpha=1.0)
    pan, _ = Follower(cfg).update(640, 240, (90.0, 90.0))       # object at the far right edge
    assert pan == 90.0 + cfg.max_step_deg


def test_deadzone_holds():
    cfg = FollowConfig()
    assert Follower(cfg).update(330, 245, (90.0, 90.0)) == (90.0, 90.0)


def test_sign_flips_direction():
    cfg = FollowConfig(smoothing_alpha=1.0, pan_sign=-1.0)
    pan, _ = Follower(cfg).update(500, 240, (90.0, 90.0))
    assert pan < 90.0


def test_limits_clamp():
    cfg = FollowConfig(smoothing_alpha=1.0, pan_limits=(80.0, 100.0))
    assert sim(cfg, (150.0, 90.0))[0] == 100.0


def test_resyncs_to_readback_when_the_arm_ignored_us():
    cfg = FollowConfig(smoothing_alpha=1.0)
    f = Follower(cfg)
    f.target = (140.0, 90.0)                                     # e.g. we were disarmed while integrating
    pan, _ = f.update(400, 240, (90.0, 90.0))
    assert 90.0 < pan <= 90.0 + cfg.max_step_deg
