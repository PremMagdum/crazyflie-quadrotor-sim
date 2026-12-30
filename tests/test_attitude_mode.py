"""Step 4d tests: AttitudeModeController (attitude loop -> rate loop -> inverse mixer)."""

import math

import numpy as np
import pytest

from quadsim.controllers.cascade import AttitudeLoop, AttitudeModeController, RateLoop
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.rotors import mixer

PARAMS = load_vehicle()
DT = 0.002
K_ATT = 5.0                      # attitude kp [1/s], P only (test value, not a tuning choice)
K_RATE = 1e-4                    # rate kp [N m/(rad/s)], P only (test value)


def make(setpoint_fn, rate_max=(math.inf, math.inf, math.inf)):
    att = AttitudeLoop({"phi": (K_ATT, 0, 0), "theta": (K_ATT, 0, 0), "psi": (K_ATT, 0, 0)},
                       DT, rate_max)
    rate = RateLoop({"p": (K_RATE, 0, 0), "q": (K_RATE, 0, 0), "r": (K_RATE, 0, 0)}, DT)
    return AttitudeModeController(att, rate, PARAMS, setpoint_fn)


def level(t):
    return np.zeros(3)


def test_hover_and_level_setpoint_gives_trim():
    x, omega_trim = hover_trim(PARAMS)
    omega = make(level)(0.0, x)
    assert omega.shape == (4,)
    assert omega == pytest.approx(omega_trim, rel=1e-12)


def test_thrust_is_weight_when_not_saturated():
    x, _ = hover_trim(PARAMS)
    omega = make(lambda t: np.array([0.1, -0.05, 0.2]))(0.0, x)
    assert mixer(omega, PARAMS)[0] == pytest.approx(PARAMS.mass * PARAMS.gravity, rel=1e-9)


def test_torques_follow_the_cascade():
    # rate_sp = K_ATT * (angle_sp - angle); tau = K_RATE * (rate_sp - rate)
    x, _ = hover_trim(PARAMS)
    x[6:9] = [0.02, -0.01, 0.05]                    # measured angles
    x[9:12] = [0.1, 0.2, -0.1]                      # measured rates
    sp = np.array([0.1, 0.0, 0.0])
    omega = make(lambda t: sp)(0.0, x)
    rate_sp = K_ATT * (sp - x[6:9])
    expected = K_RATE * (rate_sp - x[9:12])
    assert mixer(omega, PARAMS)[1:] == pytest.approx(expected, rel=1e-9)


def test_reads_angles_and_rates_from_the_state():
    # already at the setpoint angle and not rotating: no torque, so the trim command
    x, omega_trim = hover_trim(PARAMS)
    x[6:9] = [0.1, -0.1, 0.3]
    omega = make(lambda t: np.array([0.1, -0.1, 0.3]))(0.0, x)
    assert omega == pytest.approx(omega_trim, rel=1e-12)


def test_positive_roll_setpoint_speeds_up_left_rotors():
    x, _ = hover_trim(PARAMS)
    omega = make(lambda t: np.array([0.2, 0.0, 0.0]))(0.0, x)
    assert min(omega[2], omega[3]) > max(omega[0], omega[1])


def test_yaw_turns_the_short_way():
    # setpoint 179 deg, measured -179 deg: the yaw torque must be negative (turn -2 deg)
    x, _ = hover_trim(PARAMS)
    x[8] = math.radians(-179.0)
    omega = make(lambda t: np.array([0.0, 0.0, math.radians(179.0)]))(0.0, x)
    tau_z = mixer(omega, PARAMS)[3]
    assert tau_z == pytest.approx(K_RATE * K_ATT * math.radians(-2.0), rel=1e-6)


def test_rate_limits_of_the_attitude_loop_apply():
    x, _ = hover_trim(PARAMS)
    omega = make(lambda t: np.array([1.0, 0.0, 0.0]), rate_max=(0.5, 0.5, 0.5))(0.0, x)
    assert mixer(omega, PARAMS)[1] == pytest.approx(K_RATE * 0.5, rel=1e-9)


def test_setpoint_function_is_called_with_t():
    seen = []

    def setpoint(t):
        seen.append(t)
        return np.zeros(3)

    ctrl = make(setpoint)
    x, _ = hover_trim(PARAMS)
    ctrl(0.0, x)
    ctrl(0.002, x)
    assert seen == [0.0, 0.002]


def test_output_respects_rotor_limits():
    x, _ = hover_trim(PARAMS)
    omega = make(lambda t: np.array([1e3, 0.0, 0.0]))(0.0, x)   # absurd demand
    assert np.all(omega >= PARAMS.omega_min)
    assert np.all(omega <= PARAMS.omega_max)


def test_does_not_change_the_state():
    x, _ = hover_trim(PARAMS)
    x[6:12] = [0.1, 0.2, 0.3, 0.1, 0.2, 0.3]
    before = x.copy()
    make(level)(0.0, x)
    assert np.array_equal(x, before)
