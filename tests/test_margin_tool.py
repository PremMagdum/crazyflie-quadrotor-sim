"""Tests for the margin read-out in tools/margins.py, on loops with hand-worked margins.
(The loop transfer functions are tested in tests/test_margins.py.)"""

import math

import control
import pytest

from tools.margins import margin_report, margin_table

s = control.tf("s")


def test_integrator_with_lag_phase_margin():
    # L = 1 / (s (s + 1)): |L| = 1 where w^2 (w^2 + 1) = 1, w^2 = (sqrt 5 - 1) / 2,
    # w = 0.78615; PM = 180 - 90 - atan(0.78615) = 51.83 deg; phase never reaches -180, GM inf.
    m = margin_report(1 / (s * (s + 1)))
    w_gc = math.sqrt((math.sqrt(5) - 1) / 2)
    assert m["w_gain_crossover"] == pytest.approx(w_gc, rel=1e-6)
    assert m["phase_margin_deg"] == pytest.approx(90 - math.degrees(math.atan(w_gc)), abs=1e-4)
    assert m["gain_margin_upper"] == math.inf and m["gain_margin_lower"] == 0.0
    assert m["delay_margin_ms"] == pytest.approx(
        1000 * math.radians(m["phase_margin_deg"]) / w_gc, rel=1e-9)
    assert m["phase_margin_zoh_deg"] == pytest.approx(
        m["phase_margin_deg"] - math.degrees(w_gc * 0.001), rel=1e-9)
    assert m["closed_loop_stable"] is True


def test_third_order_lag_upper_gain_margin():
    # L = 2 / (s + 1)^3: phase -180 where 3 atan(w) = 180 deg, w = sqrt 3; |L| = 2 / 8,
    # so GM = 4 (+12.04 dB).
    m = margin_report(2 / (s + 1) ** 3)
    assert m["w_phase_crossover"] == pytest.approx([math.sqrt(3)], rel=1e-6)
    assert m["gain_margin_upper"] == pytest.approx(4.0, rel=1e-6)
    assert m["gain_margin_lower"] == 0.0


def test_conditionally_stable_loop_lower_gain_margin():
    # L = 2 (s + 1)^2 / s^3: phase -270 + 2 atan(w) = -180 at w = 1, where |L| = 2 x 2 = 4:
    # the gain can fall by a factor 4 (GM 0.25) before instability, and rise without limit.
    # Closed loop s^3 + 2 s^2 + 4 s + 2 is stable (Routh: 2 x 4 > 2).
    m = margin_report(2 * (s + 1) ** 2 / s ** 3)
    assert m["gain_margin_lower"] == pytest.approx(0.25, rel=1e-6)
    assert m["gain_margin_upper"] == math.inf
    assert m["closed_loop_stable"] is True


def test_unstable_closed_loop_is_reported():
    # L = 10 / (s + 1)^3: GM = 8 / 10 < 1, closed loop unstable.
    m = margin_report(10 / (s + 1) ** 3)
    assert m["closed_loop_stable"] is False


def test_state_space_loops_work_too():
    m = margin_report(control.ss(1 / (s * (s + 1))))
    assert m["phase_margin_deg"] == pytest.approx(51.827, abs=1e-3)


def test_margin_table_lines():
    table = margin_table({"test loop": 2 / (s + 1) ** 3})
    assert "| test loop |" in table and "4.00 (+12.0 dB)" in table
