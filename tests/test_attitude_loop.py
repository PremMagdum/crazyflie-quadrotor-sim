"""Step 4d tests: wrap_angle and AttitudeLoop (angles -> body-rate setpoints)."""

import math

import numpy as np
import pytest

from quadsim.controllers.cascade import AttitudeLoop, wrap_angle

DT = 0.002


# ---------- wrap_angle ----------

@pytest.mark.parametrize("a, expected", [
    (0.0, 0.0),
    (0.5, 0.5),
    (-0.5, -0.5),
    (3 * math.pi / 2, -math.pi / 2),
    (-3 * math.pi / 2, math.pi / 2),
    (2 * math.pi + 0.1, 0.1),
    (-4 * math.pi - 0.1, -0.1),
])
def test_wrap_angle(a, expected):
    assert wrap_angle(a) == pytest.approx(expected, abs=1e-12)


def test_wrap_angle_of_pi_is_plus_or_minus_pi():
    assert abs(wrap_angle(math.pi)) == pytest.approx(math.pi)


# ---------- AttitudeLoop ----------

def p_only(k_phi, k_theta, k_psi):
    return {"phi": (k_phi, 0.0, 0.0), "theta": (k_theta, 0.0, 0.0), "psi": (k_psi, 0.0, 0.0)}


def test_zero_error_gives_zero_rates():
    loop = AttitudeLoop(p_only(5.0, 5.0, 3.0), DT)
    out = loop.update(np.array([0.1, -0.2, 0.3]), np.array([0.1, -0.2, 0.3]))
    assert isinstance(out, np.ndarray)
    assert out.shape == (3,)
    assert out == pytest.approx(np.zeros(3), abs=1e-15)


def test_p_only_each_axis_uses_its_own_gain():
    # order in = [phi, theta, psi], order out = [p, q, r]
    loop = AttitudeLoop(p_only(5.0, 4.0, 3.0), DT)
    out = loop.update(np.array([0.2, -0.1, 0.4]), np.array([0.0, 0.0, 0.1]))
    assert out == pytest.approx([5.0 * 0.2, 4.0 * -0.1, 3.0 * 0.3])


def test_yaw_error_takes_the_short_way_round():
    # setpoint 179 deg, measured -179 deg: the short way is -2 deg, not +358 deg
    loop = AttitudeLoop(p_only(5.0, 5.0, 3.0), DT)
    sp = np.array([0.0, 0.0, math.radians(179.0)])
    meas = np.array([0.0, 0.0, math.radians(-179.0)])
    out = loop.update(sp, meas)
    assert out[2] == pytest.approx(3.0 * math.radians(-2.0))


def test_yaw_short_way_round_the_other_side():
    loop = AttitudeLoop(p_only(5.0, 5.0, 3.0), DT)
    sp = np.array([0.0, 0.0, math.radians(-170.0)])
    meas = np.array([0.0, 0.0, math.radians(175.0)])
    out = loop.update(sp, meas)
    assert out[2] == pytest.approx(3.0 * math.radians(15.0))


def test_yaw_measured_after_several_turns():
    # integrated yaw is not wrapped: 2 full turns + 10 deg is the same heading as 10 deg
    loop = AttitudeLoop(p_only(5.0, 5.0, 3.0), DT)
    sp = np.array([0.0, 0.0, math.radians(20.0)])
    meas = np.array([0.0, 0.0, 4 * math.pi + math.radians(10.0)])
    out = loop.update(sp, meas)
    assert out[2] == pytest.approx(3.0 * math.radians(10.0))


def test_rate_limits_clip_each_axis():
    loop = AttitudeLoop(p_only(5.0, 5.0, 5.0), DT, rate_max=(2.0, 1.5, 1.0))
    out = loop.update(np.array([1.0, -1.0, 1.0]), np.zeros(3))   # unclipped: 5, -5, 5
    assert out == pytest.approx([2.0, -1.5, 1.0])


def test_default_has_no_rate_limit():
    loop = AttitudeLoop(p_only(100.0, 100.0, 100.0), DT)
    out = loop.update(np.array([1.0, 1.0, 1.0]), np.zeros(3))
    assert out == pytest.approx([100.0, 100.0, 100.0])


def test_integral_state_is_kept_between_calls():
    gains = {"phi": (0.0, 2.0, 0.0), "theta": (0.0, 0.0, 0.0), "psi": (0.0, 0.0, 0.0)}
    loop = AttitudeLoop(gains, DT)
    sp, meas = np.array([0.1, 0.0, 0.0]), np.zeros(3)
    loop.update(sp, meas)
    out = loop.update(sp, meas)
    assert out[0] == pytest.approx(2.0 * 0.1 * 2 * DT)


def test_reset_clears_the_integral():
    gains = {"phi": (0.0, 2.0, 0.0), "theta": (0.0, 0.0, 0.0), "psi": (0.0, 0.0, 0.0)}
    loop = AttitudeLoop(gains, DT)
    sp, meas = np.array([0.1, 0.0, 0.0]), np.zeros(3)
    loop.update(sp, meas)
    loop.update(sp, meas)
    loop.reset()
    out = loop.update(sp, meas)
    assert out[0] == pytest.approx(2.0 * 0.1 * DT)


def test_does_not_change_its_inputs():
    loop = AttitudeLoop(p_only(5.0, 5.0, 3.0), DT)
    sp = np.array([0.0, 0.0, math.radians(179.0)])
    meas = np.array([0.0, 0.0, math.radians(-179.0)])
    sp0, meas0 = sp.copy(), meas.copy()
    loop.update(sp, meas)
    assert np.array_equal(sp, sp0) and np.array_equal(meas, meas0)
