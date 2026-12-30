"""Step 5f tests: the pre-registered stability check (quadsim/metrics.py, results.md C5).

Most tests build a small hand-made run: 3 s at 100 Hz, hovering exactly at the reference,
then change one thing to see that exactly one rule notices.
"""

import math

import numpy as np
import pytest

from quadsim.metrics import stability_check, tilt_angle
from tools.run_scenario import run

DEG = math.pi / 180


def hover_run(ref_angles=(0.0, 0.0, 0.0)):
    t = np.arange(301) * 0.01                       # 0 to 3 s
    states = np.zeros((301, 16))
    states[:, 2] = 1.0
    states[:, 6:9] = ref_angles
    refs = np.zeros((301, 6))
    refs[:, 2] = 1.0
    refs[:, 3:6] = ref_angles
    return t, states, refs


LAST_1S = slice(200, None)                          # t >= 2.0 s
EARLY = slice(50, 60)                               # t = 0.5 to 0.59 s


# --- tilt_angle --------------------------------------------------------------------------

def test_tilt_single_axis_is_that_angle():
    assert tilt_angle(0.2, 0.0) == pytest.approx(0.2)
    assert tilt_angle(0.0, -0.3) == pytest.approx(0.3)


def test_tilt_combined():
    assert tilt_angle(0.3, 0.4) == pytest.approx(math.acos(math.cos(0.3) * math.cos(0.4)))


def test_tilt_works_on_arrays():
    phi = np.array([0.0, 0.1, 0.2])
    theta = np.array([0.0, 0.0, 0.1])
    out = tilt_angle(phi, theta)
    assert out.shape == (3,)
    assert out[1] == pytest.approx(0.1)


# --- the five numbers --------------------------------------------------------------------

def test_perfect_hover_is_stable_in_both_modes():
    t, s, r = hover_run()
    for mode in ["position", "attitude"]:
        out = stability_check(t, s, r, mode)
        assert out["stable"]
        assert out["max_tilt"] == pytest.approx(0.0, abs=1e-12)
        assert out["min_z"] == pytest.approx(1.0)
        assert out["final_position_error"] == pytest.approx(0.0, abs=1e-12)
        assert out["final_tilt"] == pytest.approx(0.0, abs=1e-12)
        assert out["final_angle_error"] == pytest.approx(0.0, abs=1e-12)


def test_final_position_error_is_3d_and_only_the_last_second():
    t, s, r = hover_run()
    s[EARLY, 0] = 5.0                               # far away early on: not in the window
    s[250, 0:3] += [0.3, 0.4, 0.0]                  # 0.5 m in 3D, inside the window
    out = stability_check(t, s, r, "position")
    assert out["final_position_error"] == pytest.approx(0.5)


def test_window_starts_at_t_end_minus_1_s():
    t, s, r = hover_run()
    s[199, 0] = 0.9                                 # t = 1.99 s: outside
    s[200, 0] = 0.2                                 # t = 2.00 s: inside
    assert stability_check(t, s, r, "position")["final_position_error"] == pytest.approx(0.2)


def test_yaw_error_is_wrapped():
    t, s, r = hover_run(ref_angles=(0.0, 0.0, 179 * DEG))
    s[:, 8] = -179 * DEG
    out = stability_check(t, s, r, "attitude")
    assert out["final_angle_error"] == pytest.approx(2 * DEG)
    assert out["stable"]


# --- position mode -----------------------------------------------------------------------

def test_position_tilt_over_45_anywhere_is_unstable():
    t, s, r = hover_run()
    s[EARLY, 6] = 50 * DEG
    out = stability_check(t, s, r, "position")
    assert out["max_tilt"] == pytest.approx(50 * DEG)
    assert not out["stable"]


def test_position_below_ground_is_unstable():
    t, s, r = hover_run()
    s[EARLY, 2] = -0.01
    out = stability_check(t, s, r, "position")
    assert out["min_z"] == pytest.approx(-0.01)
    assert not out["stable"]


def test_position_error_limit_is_0_5_m():
    t, s, r = hover_run()
    s[LAST_1S, 0] = 0.49
    assert stability_check(t, s, r, "position")["stable"]
    s[LAST_1S, 0] = 0.51
    assert not stability_check(t, s, r, "position")["stable"]


def test_position_large_error_early_is_fine():
    t, s, r = hover_run()
    s[EARLY, 0] = 3.0
    assert stability_check(t, s, r, "position")["stable"]


def test_position_final_tilt_limit_is_15_deg():
    t, s, r = hover_run()
    s[LAST_1S, 7] = 14 * DEG
    assert stability_check(t, s, r, "position")["stable"]
    s[LAST_1S, 7] = 16 * DEG
    out = stability_check(t, s, r, "position")
    assert out["final_tilt"] == pytest.approx(16 * DEG)
    assert not out["stable"]


# --- attitude mode -----------------------------------------------------------------------

def test_attitude_ignores_position_and_height():
    # attitude mode does not control position: a vehicle that drifts and falls is still
    # "stable" if its attitude is
    t, s, r = hover_run(ref_angles=(10 * DEG, 0.0, 0.0))
    s[:, 0] = np.linspace(0.0, 3.0, 301)
    s[:, 2] = np.linspace(1.0, -2.0, 301)
    out = stability_check(t, s, r, "attitude")
    assert out["min_z"] == pytest.approx(-2.0)
    assert out["stable"]
    assert not stability_check(t, s, r, "position")["stable"]


def test_attitude_tilt_over_45_anywhere_is_unstable():
    t, s, r = hover_run(ref_angles=(10 * DEG, 0.0, 0.0))
    s[EARLY, 6] = 46 * DEG
    assert not stability_check(t, s, r, "attitude")["stable"]


def test_attitude_angle_error_limit_is_15_deg():
    t, s, r = hover_run(ref_angles=(10 * DEG, 0.0, 30 * DEG))
    s[LAST_1S, 8] = 44 * DEG                        # yaw 14 deg off
    assert stability_check(t, s, r, "attitude")["stable"]
    s[LAST_1S, 8] = 46 * DEG                        # 16 deg off
    out = stability_check(t, s, r, "attitude")
    assert out["final_angle_error"] == pytest.approx(16 * DEG)
    assert not out["stable"]


def test_attitude_negative_errors_count_too():
    # 20 deg BELOW the roll setpoint is as bad as 20 deg above it
    t, s, r = hover_run(ref_angles=(10 * DEG, 0.0, 0.0))
    s[LAST_1S, 6] = -10 * DEG
    out = stability_check(t, s, r, "attitude")
    assert out["final_angle_error"] == pytest.approx(20 * DEG)
    assert not out["stable"]


def test_negative_tilt_counts_too():
    t, s, r = hover_run()
    s[EARLY, 6] = -50 * DEG                         # rolled the other way
    out = stability_check(t, s, r, "position")
    assert out["max_tilt"] == pytest.approx(50 * DEG)
    assert not out["stable"]


def test_bad_mode_raises():
    t, s, r = hover_run()
    with pytest.raises(ValueError):
        stability_check(t, s, r, "rate")


# --- real runs through the runner --------------------------------------------------------

def test_tuned_pid_t4_is_stable(tmp_path):
    t, s, _, r = run("T4", controller="pid", animation=False, output_dir=tmp_path)
    assert stability_check(t, s, r, "position")["stable"]


def test_open_loop_mismatch_check_is_unstable(tmp_path):
    # rotor 1 at trim + 1 rad/s, no feedback: tips over (step 2: 49 deg tilt in 3 s)
    t, s, _, r = run("check_mismatch", animation=False, output_dir=tmp_path)
    out = stability_check(t, s, r, "position")
    assert out["max_tilt"] > 45 * DEG
    assert not out["stable"]
