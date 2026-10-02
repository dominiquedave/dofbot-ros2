import math

import numpy as np

from dofbot_kinematics.kinematics import HOME_Z
from dofbot_kinematics.workspace import best_pitch_map, colour, sweep


def cell(s_vals, z_vals, grid, s, z):
    return grid[int(np.argmin(abs(s_vals - s))), int(np.argmin(abs(z_vals - z)))]


def test_map_matches_known_reach():
    s, z, off, pitch = best_pitch_map(res=0.02)
    assert math.isnan(cell(s, z, off, 0.36, 0.0))                       # past max reach at table height
    assert not math.isnan(cell(s, z, off, 0.04, HOME_Z - 0.02))        # just under the home tip (s=0 is the excluded axis)
    # Table pick 25 cm out: the IK agent's finding, about 58 deg below level (32 off vertical)
    assert abs(cell(s, z, pitch, 0.24, 0.02) - (-58)) < 8


def test_straight_down_cannot_reach_the_table():
    s, z, off, _ = best_pitch_map(res=0.02)
    table = [cell(s, z, off, x, 0.02) for x in (0.16, 0.20, 0.24, 0.28)]   # 12 cm is out of reach at this height
    assert all(not math.isnan(v) and v > 5 for v in table), table


def test_sweep_rotates_the_slice():
    s = np.array([0.2]); z = np.array([0.1]); off = np.array([[10.0]])
    pts = sweep(s, z, off, yaw_limits=(0.0, math.pi / 2), yaw_step_deg=90)
    assert np.allclose(pts[0][:3], (0, 0.2, 0.1)) and np.allclose(pts[1][:3], (-0.2, 0, 0.1))


def test_colour_ends():
    assert colour(0)[1] > 0.8 and colour(0)[0] < 0.3     # green
    assert colour(120) == (1.0, 0.25, 0.2)              # red


def test_behind_the_base_is_reachable_with_the_roll_flip():
    s, z, off, _ = best_pitch_map(res=0.02)
    assert not math.isnan(cell(s, z, off, -0.16, 0.30))                # mirror of a reachable front point
