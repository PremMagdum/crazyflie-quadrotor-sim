"""Step 4c tests: RateModeController (rate loop + hover thrust + inverse mixer)."""

import numpy as np
import pytest

from quadsim.controllers.cascade import RateLoop, RateModeController
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.rotors import mixer

PARAMS = load_vehicle()
DT = 0.002
GAINS = {"p": (1e-4, 0.0, 0.0), "q": (1e-4, 0.0, 0.0), "r": (1e-4, 0.0, 0.0)}


def make(setpoint_fn):
    return RateModeController(RateLoop(GAINS, DT), PARAMS, setpoint_fn)


def zero_rates(t):
    return np.zeros(3)


def test_hover_with_zero_rate_command_gives_trim():
    x_trim, omega_trim = hover_trim(PARAMS)
    omega = make(zero_rates)(0.0, x_trim)
    assert omega.shape == (4,)
    assert omega == pytest.approx(omega_trim, rel=1e-12)


def test_thrust_is_weight_when_not_saturated():
    x_trim, _ = hover_trim(PARAMS)
    omega = make(lambda t: np.array([0.3, -0.2, 0.1]))(0.0, x_trim)
    assert mixer(omega, PARAMS)[0] == pytest.approx(PARAMS.mass * PARAMS.gravity, rel=1e-9)


def test_torques_are_the_rate_loop_output():
    # pure P: tau = kp * (setpoint - rate); the rotors must produce exactly that torque
    x, _ = hover_trim(PARAMS)
    x[9:12] = [0.1, 0.2, -0.1]                         # measured p, q, r
    omega = make(lambda t: np.array([0.5, 0.0, 0.2]))(0.0, x)
    expected = 1e-4 * (np.array([0.5, 0.0, 0.2]) - np.array([0.1, 0.2, -0.1]))
    assert mixer(omega, PARAMS)[1:] == pytest.approx(expected, rel=1e-9)


def test_positive_roll_rate_command_speeds_up_left_rotors():
    # +tau_x rolls right-side down: the left rotors (3, 4 at +y) must spin faster
    x_trim, _ = hover_trim(PARAMS)
    omega = make(lambda t: np.array([1.0, 0.0, 0.0]))(0.0, x_trim)
    assert min(omega[2], omega[3]) > max(omega[0], omega[1])


def test_reads_rates_from_the_state():
    # the vehicle already turns at the commanded rate: no error, so the trim command
    x, omega_trim = hover_trim(PARAMS)
    x[9:12] = [0.4, -0.3, 0.2]
    omega = make(lambda t: np.array([0.4, -0.3, 0.2]))(0.0, x)
    assert omega == pytest.approx(omega_trim, rel=1e-12)


def test_setpoint_function_is_called_with_t():
    seen = []

    def setpoint(t):
        seen.append(t)
        return np.zeros(3)

    ctrl = make(setpoint)
    x_trim, _ = hover_trim(PARAMS)
    ctrl(0.0, x_trim)
    ctrl(0.002, x_trim)
    assert seen == [0.0, 0.002]


def test_output_respects_rotor_limits():
    x_trim, _ = hover_trim(PARAMS)
    omega = make(lambda t: np.array([1e4, 0.0, 0.0]))(0.0, x_trim)   # absurd demand
    assert np.all(omega >= PARAMS.omega_min)
    assert np.all(omega <= PARAMS.omega_max)


def test_does_not_change_the_state():
    x, _ = hover_trim(PARAMS)
    x[9:12] = [0.1, 0.2, 0.3]
    before = x.copy()
    make(zero_rates)(0.0, x)
    assert np.array_equal(x, before)
