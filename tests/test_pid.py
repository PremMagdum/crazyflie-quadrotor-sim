"""Step 4a tests: the single-axis PID class (quadsim/controllers/pid.py)."""

import pytest

from quadsim.controllers.pid import PID

DT = 0.01


# --- each term on its own --------------------------------------------------------------

def test_proportional_only():
    pid = PID(kp=2.0, ki=0.0, kd=0.0, dt=DT)
    assert pid.update(setpoint=1.0, measurement=0.25) == pytest.approx(1.5)
    assert pid.update(setpoint=-1.0, measurement=0.0) == pytest.approx(-2.0)


def test_integral_rectangle_rule():
    # constant error 0.5 for 10 calls of 0.01 s: integral = 0.05, I part = 2 * 0.05 = 0.1
    pid = PID(kp=0.0, ki=2.0, kd=0.0, dt=DT)
    for _ in range(10):
        u = pid.update(setpoint=0.5, measurement=0.0)
    assert pid.integral == pytest.approx(0.05)
    assert u == pytest.approx(0.1)


def test_first_call_integrates_before_output():
    pid = PID(kp=0.0, ki=1.0, kd=0.0, dt=DT)
    assert pid.update(setpoint=1.0, measurement=0.0) == pytest.approx(0.01)


def test_derivative_on_measurement_ramp():
    # measurement rises 0.1 per 0.01 s = 10 units/s, so D part = -0.5 * 10 = -5
    pid = PID(kp=0.0, ki=0.0, kd=0.5, dt=DT)
    assert pid.update(setpoint=0.0, measurement=0.0) == pytest.approx(0.0)  # first call
    assert pid.update(setpoint=0.0, measurement=0.1) == pytest.approx(-5.0)
    assert pid.update(setpoint=0.0, measurement=0.2) == pytest.approx(-5.0)


def test_no_derivative_kick_on_setpoint_step():
    pid = PID(kp=0.0, ki=0.0, kd=0.5, dt=DT)
    pid.update(setpoint=0.0, measurement=1.0)
    assert pid.update(setpoint=10.0, measurement=1.0) == pytest.approx(0.0)


def test_all_three_terms_add():
    pid = PID(kp=1.0, ki=1.0, kd=1.0, dt=DT)
    pid.update(setpoint=1.0, measurement=0.0)          # integral = 0.01
    u = pid.update(setpoint=1.0, measurement=0.1)      # e = 0.9, integral = 0.019, slope 10
    assert u == pytest.approx(0.9 + 0.019 - 10.0)


# --- limits and anti-windup ------------------------------------------------------------

def test_output_is_clipped():
    pid = PID(kp=10.0, ki=0.0, kd=0.0, dt=DT, out_min=-1.0, out_max=2.0)
    assert pid.update(setpoint=1.0, measurement=0.0) == pytest.approx(2.0)
    assert pid.update(setpoint=-1.0, measurement=0.0) == pytest.approx(-1.0)
    assert pid.update(setpoint=0.1, measurement=0.0) == pytest.approx(1.0)  # inside limits


def test_no_windup_while_saturated():
    # P alone (5) is already above out_max = 1, so the integral must not grow.
    pid = PID(kp=1.0, ki=10.0, kd=0.0, dt=DT, out_min=-1.0, out_max=1.0)
    for _ in range(100):
        assert pid.update(setpoint=5.0, measurement=0.0) == pytest.approx(1.0)
    assert pid.integral == pytest.approx(0.0)
    # error reverses: the output must leave saturation at once (no stored windup to undo)
    assert pid.update(setpoint=-0.5, measurement=0.0) == pytest.approx(-0.5 - 10.0 * 0.005)


def test_windup_does_happen_without_limits():
    # same run with no limits: the integral grows (shows the test above is not trivial)
    pid = PID(kp=1.0, ki=10.0, kd=0.0, dt=DT)
    for _ in range(100):
        pid.update(setpoint=5.0, measurement=0.0)
    assert pid.integral == pytest.approx(5.0)


def test_integrates_out_of_saturation():
    # The output is held at out_min by a big negative D part. While the error is negative
    # (pushing further down) the integral is frozen; once the error is positive (pulling
    # back up) integration must resume even though the output is still saturated.
    pid = PID(kp=0.0, ki=1.0, kd=1.0, dt=DT, out_min=-1.0, out_max=1.0)
    pid.update(setpoint=0.0, measurement=0.0)                 # integral 0, first call
    # measurement jumps up 0.1 in one step: D = -10, saturates low; error -0.1 (same sign)
    pid.update(setpoint=0.0, measurement=0.1)
    assert pid.integral == pytest.approx(0.0)                 # clamped: pushing further low
    # now the error is positive (setpoint above measurement) while D still holds it low
    u = pid.update(setpoint=1.1, measurement=0.2)             # e = 0.9, D = -10
    assert u == pytest.approx(-1.0)
    assert pid.integral == pytest.approx(0.9 * DT)            # allowed: pulls back up


# --- reset -------------------------------------------------------------------------------

def test_reset_forgets_integral_and_previous_measurement():
    pid = PID(kp=0.0, ki=1.0, kd=1.0, dt=DT)
    pid.update(setpoint=1.0, measurement=0.0)
    pid.update(setpoint=1.0, measurement=0.5)
    pid.reset()
    assert pid.integral == 0.0
    assert pid.prev_measurement is None
    # first call after reset: D part 0, integral restarts from 0
    assert pid.update(setpoint=1.0, measurement=3.0) == pytest.approx(-2.0 * DT)
