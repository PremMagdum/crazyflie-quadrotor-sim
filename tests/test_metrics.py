"""Step 4b tests: step_metrics (quadsim/metrics.py), checked on signals whose metrics are
known exactly."""

import math

import numpy as np
import pytest

from quadsim.metrics import step_metrics

DT = 1e-4                      # fine grid, so sampled times are within a few DT of exact
T = np.arange(0.0, 5.0 + DT / 2, DT)


def first_order(tau):
    """y = 1 - exp(-t/tau): no overshoot, rise tau*ln 9, 2 % settling tau*ln 50."""
    return 1.0 - np.exp(-T / tau)


def second_order(zeta, wn):
    """Unit step response of wn^2 / (s^2 + 2 zeta wn s + wn^2), 0 < zeta < 1."""
    wd = wn * math.sqrt(1 - zeta**2)
    phi = math.acos(zeta)
    return 1.0 - np.exp(-zeta * wn * T) / math.sqrt(1 - zeta**2) * np.sin(wd * T + phi)


# --- first-order response: rise, settling, no overshoot, steady-state error ------------

def test_first_order_rise_and_settling():
    m = step_metrics(T, first_order(0.5), y0=0.0, r=1.0)
    assert m["rise_time"] == pytest.approx(0.5 * math.log(9), abs=3 * DT)
    assert m["settling_time"] == pytest.approx(0.5 * math.log(50), abs=3 * DT)
    assert m["overshoot_pct"] == 0.0


def test_first_order_steady_state_error():
    # mean of exp(-t/0.5) over [4, 5] s = 0.5 * (e^-8 - e^-10)
    m = step_metrics(T, first_order(0.5), y0=0.0, r=1.0)
    assert m["ss_error"] == pytest.approx(0.5 * (math.exp(-8) - math.exp(-10)), rel=1e-2)


def test_scaled_and_offset_step():
    # the T4 shape: z from 1 m to 2 m. Same times; errors scale with the step size (1 m).
    y = 1.0 + 1.0 * first_order(0.5)
    m = step_metrics(T, y, y0=1.0, r=2.0)
    assert m["rise_time"] == pytest.approx(0.5 * math.log(9), abs=3 * DT)
    assert m["settling_time"] == pytest.approx(0.5 * math.log(50), abs=3 * DT)
    # a 3 m step with the same shape: times unchanged, ss error 3x
    m3 = step_metrics(T, 3.0 * first_order(0.5), y0=0.0, r=3.0)
    assert m3["settling_time"] == pytest.approx(m["settling_time"], abs=DT)
    assert m3["ss_error"] == pytest.approx(3 * m["ss_error"], rel=1e-9)


def test_negative_step():
    m = step_metrics(T, -0.2 * first_order(0.5), y0=0.0, r=-0.2)
    assert m["rise_time"] == pytest.approx(0.5 * math.log(9), abs=3 * DT)
    assert m["settling_time"] == pytest.approx(0.5 * math.log(50), abs=3 * DT)
    assert m["overshoot_pct"] == 0.0


# --- overshoot ---------------------------------------------------------------------------

def test_second_order_overshoot():
    zeta = 0.5
    m = step_metrics(T, second_order(zeta, wn=4.0), y0=0.0, r=1.0)
    expected = 100 * math.exp(-zeta * math.pi / math.sqrt(1 - zeta**2))   # 16.30 %
    assert m["overshoot_pct"] == pytest.approx(expected, abs=1e-3)


def test_negative_step_overshoot():
    zeta = 0.5
    m = step_metrics(T, -2.0 * second_order(zeta, wn=4.0), y0=0.0, r=-2.0)
    expected = 100 * math.exp(-zeta * math.pi / math.sqrt(1 - zeta**2))
    assert m["overshoot_pct"] == pytest.approx(expected, abs=1e-3)


# --- settling: the LAST exit from the band counts, and "never settles" -----------------

def test_settling_uses_last_time_outside_band():
    # at the setpoint from 0.5 s, then a 5 % bump from 2.0 s to 2.1 s: settles at 2.1 s
    y = np.where(T < 0.5, T / 0.5, 1.0)
    y = np.where((T >= 2.0) & (T < 2.1), 1.05, y)
    m = step_metrics(T, y, y0=0.0, r=1.0)
    assert m["settling_time"] == pytest.approx(2.1, abs=2 * DT)


def test_band_argument():
    # with a 10 % band the 5 % bump no longer counts; the ramp enters 10 % at 0.45 s
    y = np.where(T < 0.5, T / 0.5, 1.0)
    y = np.where((T >= 2.0) & (T < 2.1), 1.05, y)
    m = step_metrics(T, y, y0=0.0, r=1.0, band=0.10)
    assert m["settling_time"] == pytest.approx(0.45, abs=2 * DT)


def test_never_settles_and_never_rises():
    y = 0.5 * first_order(0.5)          # stops at 50 % of the step
    m = step_metrics(T, y, y0=0.0, r=1.0)
    assert math.isnan(m["rise_time"])
    assert math.isnan(m["settling_time"])
    assert m["ss_error"] == pytest.approx(0.5, rel=1e-3)


def test_times_measured_from_first_sample():
    # the same response, but the arrays start at t = 1 s (caller sliced at the step time)
    m = step_metrics(T + 1.0, first_order(0.5), y0=0.0, r=1.0)
    assert m["rise_time"] == pytest.approx(0.5 * math.log(9), abs=3 * DT)
    assert m["settling_time"] == pytest.approx(0.5 * math.log(50), abs=3 * DT)


def test_returns_plain_numbers():
    m = step_metrics(T, first_order(0.5), y0=0.0, r=1.0)
    assert set(m) == {"rise_time", "settling_time", "overshoot_pct", "ss_error"}
    for value in m.values():
        assert isinstance(float(value), float)


# --- edge cases found in review ------------------------------------------------------------

def test_already_settled_from_the_start():
    # every sample inside the band: settled at the first sample, i.e. 0 s after t[0]
    m = step_metrics(T + 1.0, np.ones_like(T), y0=0.0, r=1.0)
    assert m["settling_time"] == 0.0


def test_only_first_sample_outside_band():
    # only sample 0 is outside the band, so the response settles at the next sample
    t = np.array([0.0, 1.0, 2.0, 3.0])
    y = np.array([0.0, 1.0, 1.0, 1.0])
    m = step_metrics(t, y, y0=0.0, r=1.0)
    assert m["settling_time"] == pytest.approx(1.0)


def test_rise_time_with_large_overshoot():
    # zeta = 0.2: after passing 90 % it swings back down to about 72 %, but it DID rise.
    # Exact 10-90 % rise time (scipy brentq on the same formula): 0.30086 s
    m = step_metrics(T, second_order(0.2, wn=4.0), y0=0.0, r=1.0)
    assert m["rise_time"] == pytest.approx(0.30086, abs=3 * DT)
