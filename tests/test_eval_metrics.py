"""Tests for the step 7 evaluation metrics in quadsim/metrics.py (results.md A3, A4 and
Amendment 3). Every expected value is worked out by hand in a comment.

The runs here are made up: a few samples with chosen positions, so the answer is known.
"""

import math

import numpy as np
import pytest

from quadsim.metrics import (MC_POSITION_TOLERANCE, RECOVERY_BAND, gust_metrics, mc_success,
                             tracking_error, wilson_interval)


def make_run(positions, angles=None):
    """States (n, 16) with the given positions (n, 3) and [phi, theta, psi] angles (n, 3);
    everything else zero."""
    positions = np.asarray(positions, dtype=float)
    states = np.zeros((len(positions), 16))
    states[:, 0:3] = positions
    if angles is not None:
        states[:, 6:9] = np.asarray(angles, dtype=float)
    return states


def hover_refs(n, position=(0.0, 0.0, 1.0)):
    """References (n, 6): a fixed position, all angles zero."""
    refs = np.zeros((n, 6))
    refs[:, 0:3] = position
    return refs


# --- tracking_error -----------------------------------------------------------------------

def test_tracking_error_zero_when_on_the_reference():
    refs = hover_refs(5)
    out = tracking_error(make_run(refs[:, :3]), refs)
    assert out["rms"] == pytest.approx(0.0, abs=1e-15)
    assert out["max"] == pytest.approx(0.0, abs=1e-15)


def test_tracking_error_uses_the_3d_distance():
    # Offset (0.03, 0.04, 0) at every sample: distance 0.05 m (a 3-4-5 triangle).
    refs = hover_refs(4)
    out = tracking_error(make_run(refs[:, :3] + [0.03, 0.04, 0.0]), refs)
    assert out["rms"] == pytest.approx(0.05)
    assert out["max"] == pytest.approx(0.05)


def test_tracking_error_rms_is_root_mean_square_not_mean():
    # Errors 0 and 0.2 m: mean of squares (0 + 0.04) / 2 = 0.02, so RMS = sqrt(0.02) = 0.14142
    # (the plain mean would be 0.1).
    refs = hover_refs(2)
    positions = refs[:, :3] + [[0.0, 0.0, 0.0], [0.0, 0.0, 0.2]]
    out = tracking_error(make_run(positions), refs)
    assert out["rms"] == pytest.approx(math.sqrt(0.02))
    assert out["max"] == pytest.approx(0.2)


def test_tracking_error_follows_a_moving_reference():
    # Reference moves along x; the vehicle is 0.1 m behind it at every sample.
    refs = hover_refs(3)
    refs[:, 0] = [0.0, 0.5, 1.0]
    positions = refs[:, :3] - [0.1, 0.0, 0.0]
    out = tracking_error(make_run(positions), refs)
    assert out["rms"] == pytest.approx(0.1)
    assert out["max"] == pytest.approx(0.1)


def test_tracking_error_ignores_angles():
    # Only positions count: angle columns of states and refs must not change the answer.
    refs = hover_refs(3)
    states = make_run(refs[:, :3] + [0.1, 0.0, 0.0], angles=[[0.3, -0.2, 1.0]] * 3)
    refs[:, 3:] = [0.5, 0.5, -1.0]
    out = tracking_error(states, refs)
    assert out["rms"] == pytest.approx(0.1)


# --- gust_metrics -------------------------------------------------------------------------
# Samples every 0.5 s from 0 to 10 s (21 samples); onset at 2 s; deviation in x only, so
# the deviation d at each sample is just the x value.

T = np.arange(21) * 0.5


def gust_run(x_values):
    """Run with x = x_values (21,), y = 0, z = 1; refs at hover (0, 0, 1)."""
    positions = np.zeros((21, 3))
    positions[:, 0] = x_values
    positions[:, 2] = 1.0
    return make_run(positions), hover_refs(21)


def test_gust_recovery_from_last_sample_outside_band():
    # d = 0.1 m at t = 2.5 ... 4.0 s, 0.01 m elsewhere. Last sample outside 5 cm: t = 4.0 s,
    # so the first sample after it is t = 4.5 s; recovery = 4.5 - 2.0 = 2.5 s.
    x = np.full(21, 0.01)
    x[(T >= 2.5) & (T <= 4.0)] = 0.1
    states, refs = gust_run(x)
    out = gust_metrics(T, states, refs, onset=2.0)
    assert out["recovery_time"] == pytest.approx(2.5)
    assert out["peak_deviation"] == pytest.approx(0.1)


def test_gust_recovery_uses_the_last_excursion_not_the_first():
    # Outside at t = 3.0 s, back inside, outside again at t = 6.0 s. The settling-time
    # convention takes the LAST one: recovery = 6.5 - 2.0 = 4.5 s.
    x = np.zeros(21)
    x[T == 3.0] = 0.08
    x[T == 6.0] = 0.06
    states, refs = gust_run(x)
    out = gust_metrics(T, states, refs, onset=2.0)
    assert out["recovery_time"] == pytest.approx(4.5)
    assert out["peak_deviation"] == pytest.approx(0.08)


def test_gust_never_outside_band_recovers_at_zero():
    states, refs = gust_run(np.full(21, 0.03))
    out = gust_metrics(T, states, refs, onset=2.0)
    assert out["recovery_time"] == 0.0
    assert out["peak_deviation"] == pytest.approx(0.03)


def test_gust_outside_band_at_the_end_never_recovers():
    x = np.zeros(21)
    x[T >= 5.0] = 0.2
    states, refs = gust_run(x)
    out = gust_metrics(T, states, refs, onset=2.0)
    assert math.isnan(out["recovery_time"])
    assert out["peak_deviation"] == pytest.approx(0.2)


def test_gust_ignores_samples_before_onset():
    # A large deviation at t = 1.0 s (before onset) counts for neither number.
    x = np.full(21, 0.01)
    x[T == 1.0] = 0.5
    x[T == 3.0] = 0.07
    states, refs = gust_run(x)
    out = gust_metrics(T, states, refs, onset=2.0)
    assert out["peak_deviation"] == pytest.approx(0.07)
    assert out["recovery_time"] == pytest.approx(3.5 - 2.0)


def test_gust_band_is_strictly_greater_than():
    # d exactly 0.05 m is NOT outside the 5 cm band (A3: "within 5 cm").
    states, refs = gust_run(np.full(21, RECOVERY_BAND))
    out = gust_metrics(T, states, refs, onset=2.0)
    assert out["recovery_time"] == 0.0


def test_gust_deviation_is_3d():
    # Offset (0, 0.06, 0.08) from t = 2.0 to 3.0 s: d = 0.1 m (6-8-10).
    positions = np.tile([0.0, 0.0, 1.0], (21, 1))
    window = (T >= 2.0) & (T <= 3.0)
    positions[window] += [0.0, 0.06, 0.08]
    out = gust_metrics(T, make_run(positions), hover_refs(21), onset=2.0)
    assert out["peak_deviation"] == pytest.approx(0.1)
    assert out["recovery_time"] == pytest.approx(3.5 - 2.0)


def test_gust_onset_zero_uses_the_whole_run():
    # E3b: onset 0, so the sample at t = 1.0 s counts.
    x = np.zeros(21)
    x[T == 1.0] = 0.15
    states, refs = gust_run(x)
    out = gust_metrics(T, states, refs, onset=0.0)
    assert out["peak_deviation"] == pytest.approx(0.15)
    assert out["recovery_time"] == pytest.approx(1.5)


# --- mc_success ---------------------------------------------------------------------------

TARGET = np.array([1.0, 0.0, 2.0])
T_MC = np.linspace(0.0, 10.0, 11)


def mc_run(final_offset=(0.0, 0.0, 0.0), roll_deg=None, z_dip=None):
    """11 samples: start at (0, 0, 1), end at TARGET + final_offset; optional roll profile
    [deg] (11,) and one sample's z replaced by z_dip."""
    positions = np.linspace([0.0, 0.0, 1.0], TARGET, 11)
    positions[-1] = TARGET + np.asarray(final_offset)
    if z_dip is not None:
        positions[3, 2] = z_dip
    angles = np.zeros((11, 3))
    if roll_deg is not None:
        angles[:, 0] = np.radians(roll_deg)
    return make_run(positions, angles)


def test_mc_success_on_target():
    out = mc_success(T_MC, mc_run(), TARGET)
    assert out["success"] is True
    assert out["final_position_error"] == pytest.approx(0.0, abs=1e-12)
    assert out["min_z"] == pytest.approx(1.0)


def test_mc_final_error_is_3d_and_at_the_last_sample():
    # Last sample offset (0.0594, 0, 0.0792): 0.099 m (0.99 x a 6-8-10 triangle); just inside.
    out = mc_success(T_MC, mc_run(final_offset=(0.0594, 0.0, 0.0792)), TARGET)
    assert out["final_position_error"] == pytest.approx(0.099)
    assert out["success"] is True


def test_mc_fails_outside_the_tolerance():
    out = mc_success(T_MC, mc_run(final_offset=(0.0, 0.11, 0.0)), TARGET)
    assert out["final_position_error"] == pytest.approx(0.11)
    assert out["success"] is False


def test_mc_early_position_error_does_not_matter():
    # The run starts 2.2 m from the target; only the last sample is judged.
    out = mc_success(T_MC, mc_run(), TARGET)
    assert out["success"] is True


def test_mc_tilt_limit():
    roll = np.zeros(11)
    roll[5] = 44.0
    ok = mc_success(T_MC, mc_run(roll_deg=roll), TARGET)
    assert ok["max_tilt"] == pytest.approx(np.radians(44.0))
    assert ok["success"] is True
    roll[5] = 46.0
    bad = mc_success(T_MC, mc_run(roll_deg=roll), TARGET)
    assert bad["success"] is False


def test_mc_tilt_combines_roll_and_pitch():
    # roll 35 deg and pitch 35 deg: cos(tilt) = cos^2(35 deg) = 0.671, tilt = 47.9 deg > 45.
    states = mc_run()
    states[5, 6] = states[5, 7] = np.radians(35.0)
    out = mc_success(T_MC, states, TARGET)
    assert np.degrees(out["max_tilt"]) == pytest.approx(
        np.degrees(np.arccos(np.cos(np.radians(35.0)) ** 2)))
    assert out["success"] is False


def test_mc_fails_if_z_goes_below_zero():
    out = mc_success(T_MC, mc_run(z_dip=-0.01), TARGET)
    assert out["min_z"] == pytest.approx(-0.01)
    assert out["success"] is False


def test_mc_diverged_run_with_nan_is_a_failure_not_an_error():
    states = mc_run()
    states[6:, :] = np.nan
    out = mc_success(T_MC, states, TARGET)
    assert out["success"] is False
    assert isinstance(out["success"], bool)


# --- wilson_interval ----------------------------------------------------------------------
# z = 1.96, z^2 = 3.8416.

def test_wilson_worked_example():
    # 297 / 300 (worked in chat): (0.97102, 0.99659).
    low, high = wilson_interval(297, 300)
    assert low == pytest.approx(0.971016, abs=1e-6)
    assert high == pytest.approx(0.996593, abs=1e-6)


def test_wilson_all_successes():
    # p = 1: half = (z^2 / 600) / (1 + z^2 / 300), so centre + half = 1 exactly and
    # low = 1 / (1 + z^2 / 300) = 1 / 1.0128053 = 0.987357.
    low, high = wilson_interval(300, 300)
    assert high == pytest.approx(1.0)
    assert low == pytest.approx(1.0 / (1.0 + 3.8416 / 300))


def test_wilson_no_successes():
    # p = 0: low = 0, high = (z^2 / 300) / (1 + z^2 / 300) = 0.012643.
    low, high = wilson_interval(0, 300)
    assert low == pytest.approx(0.0, abs=1e-12)
    assert high == pytest.approx((3.8416 / 300) / (1.0 + 3.8416 / 300))


def test_wilson_is_symmetric():
    # k successes and k failures mirror each other about 1/2.
    low, high = wilson_interval(40, 300)
    low_m, high_m = wilson_interval(260, 300)
    assert low == pytest.approx(1.0 - high_m)
    assert high == pytest.approx(1.0 - low_m)


def test_wilson_contains_the_point_estimate_and_narrows_with_n():
    low1, high1 = wilson_interval(9, 10)
    low2, high2 = wilson_interval(270, 300)
    assert low1 < 0.9 < high1
    assert low2 < 0.9 < high2
    assert (high2 - low2) < (high1 - low1)


def test_wilson_z_changes_width():
    # A 99 % interval (z = 2.576) is wider than the 95 % one.
    low95, high95 = wilson_interval(285, 300)
    low99, high99 = wilson_interval(285, 300, z=2.576)
    assert low99 < low95 and high99 > high95


@pytest.mark.parametrize("k, n", [(-1, 300), (301, 300), (0, 0)])
def test_wilson_rejects_bad_counts(k, n):
    with pytest.raises(ValueError):
        wilson_interval(k, n)
