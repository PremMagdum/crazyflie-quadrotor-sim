"""Step 4c tests: the body-rate loop (quadsim/controllers/cascade.py, RateLoop)."""

import numpy as np
import pytest

from quadsim.controllers.cascade import RateLoop

DT = 0.002
GAINS = {"p": (2.0, 0.0, 0.0), "q": (3.0, 0.0, 0.0), "r": (5.0, 0.0, 0.0)}


def test_zero_error_gives_zero_torque():
    loop = RateLoop(GAINS, DT)
    tau = loop.update(np.zeros(3), np.zeros(3))
    assert isinstance(tau, np.ndarray)
    assert tau.shape == (3,)
    assert np.all(tau == 0.0)


def test_each_axis_uses_its_own_gains():
    # pure P: tau_i = kp_i * (setpoint_i - rate_i)
    loop = RateLoop(GAINS, DT)
    tau = loop.update(np.array([1.0, 1.0, 1.0]), np.array([0.5, 0.0, 1.2]))
    assert tau == pytest.approx([2.0 * 0.5, 3.0 * 1.0, 5.0 * (-0.2)])


def test_sign_positive_error_gives_positive_torque():
    # rate too low about an axis -> push it up -> positive torque about that axis
    loop = RateLoop(GAINS, DT)
    tau = loop.update(np.array([0.1, 0.2, 0.3]), np.zeros(3))
    assert np.all(tau > 0)


def test_axes_keep_separate_integrators():
    gains = {"p": (0.0, 1.0, 0.0), "q": (0.0, 1.0, 0.0), "r": (0.0, 1.0, 0.0)}
    loop = RateLoop(gains, DT)
    for _ in range(10):                      # error on p only, 10 calls
        tau = loop.update(np.array([1.0, 0.0, 0.0]), np.zeros(3))
    assert tau == pytest.approx([10 * DT, 0.0, 0.0])
    tau = loop.update(np.array([0.0, 1.0, 0.0]), np.zeros(3))   # now on q only, once
    assert tau == pytest.approx([10 * DT, 1 * DT, 0.0])        # p keeps its integral


def test_derivative_on_measurement_per_axis():
    gains = {"p": (0.0, 0.0, 1.0), "q": (0.0, 0.0, 2.0), "r": (0.0, 0.0, 0.0)}
    loop = RateLoop(gains, DT)
    loop.update(np.zeros(3), np.zeros(3))
    tau = loop.update(np.zeros(3), np.array([0.01, 0.01, 0.01]))
    # D part = -kd * (change in measurement) / dt
    assert tau == pytest.approx([-1.0 * 0.01 / DT, -2.0 * 0.01 / DT, 0.0])


def test_reset_clears_all_axes():
    gains = {"p": (0.0, 1.0, 1.0), "q": (0.0, 1.0, 1.0), "r": (0.0, 1.0, 1.0)}
    loop = RateLoop(gains, DT)
    for _ in range(5):
        loop.update(np.ones(3), np.full(3, 0.3))
    loop.reset()
    tau = loop.update(np.zeros(3), np.full(3, 0.7))
    # integral back to 0, and no derivative on the first call after reset
    assert tau == pytest.approx([-0.7 * DT, -0.7 * DT, -0.7 * DT])


def test_torque_limits_per_axis():
    loop = RateLoop(GAINS, DT, torque_max=(1.0, 2.0, 3.0))
    tau = loop.update(np.array([10.0, -10.0, 10.0]), np.zeros(3))
    assert tau == pytest.approx([1.0, -2.0, 3.0])


def test_default_has_no_torque_limit():
    loop = RateLoop(GAINS, DT)
    tau = loop.update(np.array([100.0, 0.0, 0.0]), np.zeros(3))
    assert tau[0] == pytest.approx(200.0)
