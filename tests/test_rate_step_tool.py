"""Tests for the rotor-mismatch disturbance in tools/rate_step.py."""

import math

import numpy as np
import pytest

from quadsim.params import load_vehicle
from quadsim.rotors import mixer
from tools.rate_step import with_rotor_mismatch

PARAMS = load_vehicle()
OMEGA = np.array([1900.0, 1900.0, 1900.0, 1900.0])


def constant_controller(t, x):
    return OMEGA


def test_rotor_1_gives_the_extra_thrust_after_t_on():
    ctrl = with_rotor_mismatch(constant_controller, 1.0, 0.5, PARAMS)
    omega = ctrl(0.5, None)
    assert omega[0] == pytest.approx(1900.0 * math.sqrt(1.01))
    assert np.array_equal(omega[1:], OMEGA[1:])
    t_1 = PARAMS.k_thrust * omega[0] ** 2
    assert t_1 == pytest.approx(1.01 * PARAMS.k_thrust * 1900.0**2)


def test_no_change_before_t_on():
    ctrl = with_rotor_mismatch(constant_controller, 1.0, 0.5, PARAMS)
    assert np.array_equal(ctrl(0.498, None), OMEGA)


def test_does_not_change_the_wrapped_controllers_array():
    ctrl = with_rotor_mismatch(constant_controller, 1.0, 0.0, PARAMS)
    ctrl(0.0, None)
    assert np.array_equal(OMEGA, [1900.0] * 4)


def test_respects_the_upper_motor_limit():
    def flat_out(t, x):
        return np.full(4, PARAMS.omega_max)

    ctrl = with_rotor_mismatch(flat_out, 5.0, 0.0, PARAMS)
    assert ctrl(0.0, None)[0] == PARAMS.omega_max


def test_mismatch_disturbs_all_three_axes():
    ctrl = with_rotor_mismatch(constant_controller, 1.0, 0.0, PARAMS)
    u = mixer(ctrl(0.0, None), PARAMS) - mixer(OMEGA, PARAMS)
    assert np.all(np.abs(u[1:]) > 0)
