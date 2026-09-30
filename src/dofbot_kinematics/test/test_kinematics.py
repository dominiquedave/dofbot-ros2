"""FK/IK tests, no hardware. The URDF cross-check rebuilds the chain from the XML on its own, so a
wrong constant in kinematics.py fails here rather than on the arm."""
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from dofbot_kinematics import kinematics as K

RNG = np.random.default_rng(20260929)
MM = 1e-3


def _urdf_path():
    here = os.path.dirname(os.path.abspath(__file__))
    p = os.path.normpath(os.path.join(here, "..", "..", "dofbot_description", "urdf", "dofbot.urdf"))
    if os.path.exists(p):
        return p
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("dofbot_description"), "urdf", "dofbot.urdf")
    except Exception:
        pytest.skip("dofbot_description URDF not found")


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, q):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(q) * kx + (1 - math.cos(q)) * kx @ kx


@pytest.fixture(scope="module")
def urdf_chain():
    """[(name, origin 4x4, axis, (lower, upper))] from base_link to link5, in chain order."""
    root = ET.parse(_urdf_path()).getroot()
    by_parent = {j.find("parent").get("link"): j for j in root.findall("joint")}
    chain, link = [], "base_link"
    while link in by_parent:
        j = by_parent[link]
        o = j.find("origin")
        t = np.eye(4)
        t[:3, :3] = _rpy(*map(float, o.get("rpy").split()))
        t[:3, 3] = [float(v) for v in o.get("xyz").split()]
        lim = j.find("limit")
        chain.append((j.get("name"), t, [float(v) for v in j.find("axis").get("xyz").split()],
                      (float(lim.get("lower")), float(lim.get("upper")))))
        link = j.find("child").get("link")
    assert link == "link5"
    return chain


def _urdf_fk(chain, q):
    t = np.eye(4)
    for (_, origin, axis, _), qi in zip(chain, q):
        r = np.eye(4)
        r[:3, :3] = _axis_angle(axis, qi)
        t = t @ origin @ r
    return t


def _random_joints(limits=K.JOINT_LIMITS, n=500):
    lo, hi = np.array(limits).T
    return RNG.uniform(lo, hi, size=(n, 5))


def _angle_diff(a, b):
    return max(abs(K.wrap(x - y)) for x, y in zip(a, b))


# --- FK -----------------------------------------------------------------------------------------

def test_home_is_straight_up_at_0457():
    t = K.fk([0.0] * 5)
    assert t[2, 3] == pytest.approx(0.457, abs=0.5 * MM)
    assert t[2, 3] == pytest.approx(K.HOME_Z, abs=1e-12)
    assert np.hypot(t[0, 3], t[1, 3]) < 3 * MM          # only the CAD offsets LINK_B, LINK_C
    np.testing.assert_allclose(t[:3, :3], np.eye(3), atol=1e-12)


def test_servo_convention_matches_dofbot_hw():
    assert K.rad_to_servo_deg([0.0] * 5) == [90.0] * 5
    np.testing.assert_allclose(K.servo_deg_to_rad([0, 180, 90, 45, 270]),
                               [-math.pi / 2, math.pi / 2, 0, -math.pi / 4, math.pi])
    np.testing.assert_allclose(K.JOINT_LIMITS[0], np.radians([-85, 85]))
    np.testing.assert_allclose(K.JOINT_LIMITS[4], np.radians([-85, 175]))


def test_joint_names_and_limits_match_urdf(urdf_chain):
    assert tuple(j[0] for j in urdf_chain) == K.JOINT_NAMES
    for (_, _, _, urdf_lim), lim, ulim in zip(urdf_chain, K.JOINT_LIMITS, K.URDF_LIMITS):
        assert ulim == pytest.approx(urdf_lim)
        assert urdf_lim[0] <= lim[0] < lim[1] <= urdf_lim[1]   # servo limits inside the URDF's


def test_fk_matches_urdf_chain(urdf_chain):
    # 1e-5, not 1e-12: the URDF writes pi/2 as 1.5708 (3.7e-6 rad short), fk() uses exact pi/2.
    # The worst case is ~2e-6 m, far below anything the servos resolve.
    for q in np.vstack([np.zeros(5), _random_joints(K.URDF_LIMITS, 300)]):
        np.testing.assert_allclose(K.fk(q), _urdf_fk(urdf_chain, q), atol=1e-5)


def test_tool_offset_moves_along_approach():
    q = _random_joints(n=1)[0]
    t0, t1 = K.fk(q), K.fk(q, tool_offset=-0.015)
    np.testing.assert_allclose(t1[:3, 3], t0[:3, 3] - 0.015 * t0[:3, 2], atol=1e-12)


def test_fk_matches_kdl(urdf_chain):
    kdl = pytest.importorskip("PyKDL")
    chain = kdl.Chain()
    for _, origin, axis, _ in urdf_chain:
        r = kdl.Rotation(*origin[:3, :3].ravel())
        f = kdl.Frame(r, kdl.Vector(*origin[:3, 3]))
        # as kdl_parser does it: the joint axis passes through the child origin, then f_tip = origin
        j = kdl.Joint(f.p, r * kdl.Vector(*axis), kdl.Joint.RotAxis)
        chain.addSegment(kdl.Segment(j, f))
    solver = kdl.ChainFkSolverPos_recursive(chain)
    for q in _random_joints(K.URDF_LIMITS, 50):
        arr = kdl.JntArray(5)
        for i, v in enumerate(q):
            arr[i] = v
        out = kdl.Frame()
        solver.JntToCart(arr, out)
        pos = [out.p[i] for i in range(3)]
        rot = [[out.M[i, j] for j in range(3)] for i in range(3)]
        np.testing.assert_allclose(K.fk(q)[:3, 3], pos, atol=1e-5)
        np.testing.assert_allclose(K.fk(q)[:3, :3], rot, atol=1e-5)


# --- IK round trips ------------------------------------------------------------------------------

@pytest.mark.parametrize("tool_offset", [0.0, -0.015])
def test_round_trip_random_configs(tool_offset):
    for q in _random_joints(n=1000):
        target = K.target_from_joints(q, tool_offset)
        sols = K.ik(*target, tool_offset=tool_offset)
        assert sols, f"no solution for reachable {q}"
        assert min(_angle_diff(s, q) for s in sols) < 1e-6, "original config not among solutions"
        t_want = K.fk(q, tool_offset)
        r = math.hypot(*t_want[:2, 3])
        for s in sols:
            assert K._in_limits(s, K.JOINT_LIMITS)
            t = K.fk(s, tool_offset)
            assert np.linalg.norm(t[:3, 3] - t_want[:3, 3]) < MM
            np.testing.assert_allclose(K.target_from_joints(s, tool_offset)[3:], target[3:], atol=1e-9)
            same_branch = abs(K.wrap(s[0] - q[0])) < 1e-6
            if same_branch:     # identical plane: whole rotation must match
                np.testing.assert_allclose(t[:3, :3], t_want[:3, :3], atol=1e-9)
            else:               # mirrored plane: approach agrees up to the LINK_C yaw skew
                ang = math.acos(np.clip(t[:3, 2] @ t_want[:3, 2], -1, 1))
                assert ang <= 2 * math.asin(min(1.0, K.LINK_C / r)) + 1e-6


def test_solutions_sorted_by_seed():
    hits = 0
    for q in _random_joints(n=300):
        target = K.target_from_joints(q)
        sols = K.ik(*target)
        if len(sols) < 2:
            continue
        hits += 1
        for s in sols:
            assert _angle_diff(K.ik(*target, seed=s)[0], s) < 1e-9
        d = [sum(K.wrap(v) ** 2 for v in s) for s in sols]    # default seed = home
        assert d == sorted(d)
    assert hits > 50


def test_elbow_up_and_down():
    target = K.target_from_joints([0.0, -0.5, -0.6, -0.4, 0.0])
    q3 = sorted(s[2] for s in K.ik(*target) if abs(s[0]) < 1e-6)
    assert q3 == pytest.approx([-0.6, 0.6])


def _approach(pitch, x, y):
    u = np.array([x, y]) / math.hypot(x, y)
    return np.array([math.cos(pitch) * u[0], math.cos(pitch) * u[1], math.sin(pitch)])


def test_tilted_pick_from_table():
    """The vendor-style grasp: fingertips on a block 20 cm out, approach 60 deg below level."""
    x, y, z, pitch = 0.05, 0.2, 0.02, math.radians(-60)
    sols = K.ik(x, y, z, pitch, roll=0.3)
    assert sols
    t = K.fk(sols[0])
    np.testing.assert_allclose(t[:3, 3], [x, y, z], atol=1e-9)
    np.testing.assert_allclose(t[:3, 2], _approach(pitch, x, y), atol=2 * K.LINK_C / 0.2)
    assert sols[0][0] == pytest.approx(math.atan2(y, x) - math.pi / 2, abs=0.01)   # faces the target


def test_vertical_approach_only_reaches_below_the_base_plane():
    """0.184 m from wrist pitch to fingertips: pointing straight down, the tip can't get to the
    table (z ~ 0) with joints within the servo limits. Documented here so nobody expects it."""
    sols = K.ik(0.0, 0.13, -0.02, -math.pi / 2)
    assert sols
    np.testing.assert_allclose(K.fk(sols[0])[:3, 2], [0, 0, -1], atol=1e-9)
    assert all(not K.ik(0.0, y, 0.02, -math.pi / 2) for y in np.arange(0.0, 0.35, 0.005))


def test_roll_is_a_world_rotation_about_the_approach():
    t0 = K.fk(K.ik(0.0, 0.2, 0.02, math.radians(-60), roll=0.0)[0])
    t1 = K.fk(K.ik(0.0, 0.2, 0.02, math.radians(-60), roll=0.5)[0])
    np.testing.assert_allclose(t0[:3, 2], t1[:3, 2], atol=1e-12)
    assert math.acos(np.clip(t0[:3, 0] @ t1[:3, 0], -1, 1)) == pytest.approx(0.5, abs=1e-9)
    assert abs(t0[:3, 0] @ [1, 0, 0]) == pytest.approx(1.0, abs=1e-3)   # roll 0: jaws across the plane


def test_table_annulus_with_pitch_search():
    for r in np.linspace(0.15, 0.28, 6):
        for az in np.radians(np.linspace(10, 170, 9)):
            for z in (0.0, 0.03, 0.1):
                x, y = r * math.cos(az), r * math.sin(az)
                pitch, sols = K.ik_any_pitch(x, y, z)
                assert sols, (x, y, z)
                t = K.fk(sols[0])
                assert np.linalg.norm(t[:3, 3] - [x, y, z]) < MM
                assert K.target_from_joints(sols[0])[3] == pytest.approx(pitch, abs=1e-9)


def test_pitch_search_prefers_requested_pitch():
    pitch, _ = K.ik_any_pitch(0.0, 0.13, -0.02)
    assert pitch == pytest.approx(-math.pi / 2)
    pitch, _ = K.ik_any_pitch(0.0, 0.25, 0.02)          # too far for a vertical approach
    assert -math.pi / 2 < pitch <= 0.0
    assert K.ik(0.0, 0.25, 0.02, -math.pi / 2) == []
    assert K.ik(0.0, 0.25, 0.02, pitch)
    pitch, _ = K.ik_any_pitch(0.0, 0.3, 0.15, prefer=0.0)   # level reach
    assert pitch == pytest.approx(0.0)


def test_unreachable_close_to_the_base():
    assert K.ik_any_pitch(0.0, 0.1, 0.02) == (None, [])   # would need joint4 past 85 deg


# --- failures ------------------------------------------------------------------------------------

@pytest.mark.parametrize("xyz", [(0.0, 0.5, 0.1), (0.3, 0.3, 0.3), (0.0, 0.0, 0.6), (0.0, 0.0, 0.3)])
def test_unreachable_returns_empty(xyz):
    assert K.ik(*xyz, pitch=0.0) == []
    assert K.ik_any_pitch(*xyz) == (None, [])


def test_nothing_past_max_reach():
    far = K.L2 + K.L3 + K.LINK_A + 0.001
    for az in np.linspace(0, 2 * math.pi, 12, endpoint=False):
        p = (far * math.cos(az), far * math.sin(az), K.H_SHOULDER)
        assert K.ik_any_pitch(*p, limits=K.URDF_LIMITS) == (None, [])


def test_joint_limit_rejection():
    q = np.array([0.2, math.radians(88), 0.3, 0.2, 0.1])     # joint2 beyond servo limit 85 deg
    target = K.target_from_joints(q)
    assert not any(_angle_diff(s, q) < 1e-6 for s in K.ik(*target))
    assert any(_angle_diff(s, q) < 1e-6 for s in K.ik(*target, limits=K.URDF_LIMITS))
    # joint5 range is -85..175 deg. Top-down at the front, only the facing branch reaches, and
    # roll -120 deg would need joint5 = -120 deg (or +240): rejected. -80 deg is fine.
    assert K.ik(0.0, 0.13, -0.02, -math.pi / 2, roll=math.radians(-120)) == []
    assert K.ik(0.0, 0.13, -0.02, -math.pi / 2, roll=math.radians(-80))


def test_every_solution_is_inside_limits():
    for q in _random_joints(K.URDF_LIMITS, 500):
        for s in K.ik(*K.target_from_joints(q)):
            assert K._in_limits(s, K.JOINT_LIMITS)


def test_library_does_not_import_rclpy():
    code = "import sys, dofbot_kinematics.kinematics; print('rclpy' in sys.modules)"
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
    assert out.stdout.strip() == "False"
