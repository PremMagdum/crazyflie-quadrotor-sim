"""Step 1d tests: the RK4 integrator, on simple systems with known exact answers."""

import numpy as np
import pytest

from quadsim.integrator import rk4_step


def decay(t, x, u, params):
    """x_dot = -x. Exact solution: x(t) = x0 * exp(-t)."""
    return -x


def oscillator(t, x, u, params):
    """Harmonic oscillator, x = [position, velocity], omega = 1 rad/s.
    Exact solution from [1, 0]: position = cos t, velocity = -sin t."""
    return np.array([x[1], -x[0]])


def run(f, x0, t_end, dt, u=None, params=None):
    """Take n = t_end/dt RK4 steps from t = 0 and return the final state."""
    n = round(t_end / dt)
    t, x = 0.0, np.array(x0, dtype=float)
    for _ in range(n):
        x = rk4_step(f, t, x, u, dt, params)
        t += dt
    return x


def test_one_step_of_decay_matches_rk4_by_hand():
    # For x_dot = -x, one RK4 step multiplies x by exactly 1 - h + h^2/2 - h^3/6 + h^4/24
    # (the first five terms of the Taylor series of e^-h). With h = 0.1 that is 0.9048375.
    x1 = rk4_step(decay, 0.0, np.array([1.0]), None, 0.1, None)
    assert x1[0] == pytest.approx(0.9048375, abs=1e-15)


def test_uses_time_correctly():
    # x_dot = 3 t^2, so x(t) = t^3 (from x = 0 at t = 0). RK4 integrates cubics in t exactly,
    # but only if each stage is evaluated at the right time (t, t + dt/2, t + dt/2, t + dt).
    def f(t, x, u, params):
        return np.array([3.0 * t**2])
    x = rk4_step(f, 1.0, np.array([1.0]), None, 0.5, None)   # from t = 1 to t = 1.5
    assert x[0] == pytest.approx(1.5**3, abs=1e-14)


def test_passes_u_and_params_to_f():
    # x_dot = u * params, constant, so one step adds dt * u * params.
    def f(t, x, u, params):
        return np.array([u * params])
    x = rk4_step(f, 0.0, np.array([0.0]), 2.0, 0.1, 3.0)
    assert x[0] == pytest.approx(0.6, abs=1e-15)


def test_does_not_change_the_input_state():
    x0 = np.array([1.0, 0.0])
    x0_copy = x0.copy()
    rk4_step(oscillator, 0.0, x0, None, 0.1, None)
    np.testing.assert_array_equal(x0, x0_copy)


def test_oscillator_one_period_is_accurate():
    # After one full period (2 pi s) the oscillator is back at [1, 0].
    x = run(oscillator, [1.0, 0.0], 2 * np.pi, dt=2 * np.pi / 1000)
    np.testing.assert_allclose(x, [1.0, 0.0], atol=1e-10)


def test_error_falls_16x_when_step_halves():
    # RK4 is 4th order: global error ~ C * dt^4, so halving dt divides the error by 2^4 = 16.
    t_end = 2.0
    exact = np.exp(-t_end)
    errors = []
    for dt in [0.2, 0.1, 0.05]:
        errors.append(abs(run(decay, [1.0], t_end, dt)[0] - exact))
    ratios = [errors[0] / errors[1], errors[1] / errors[2]]
    for ratio in ratios:
        assert 14 < ratio < 18, f"error ratios {ratios}, expected about 16"


def test_quadrotor_hover_stays_put():
    # The real system: one step from hover with thrust = weight leaves the state unchanged.
    from quadsim.dynamics import state_derivative
    from quadsim.params import load_vehicle
    params = load_vehicle()
    x0 = np.zeros(12)
    x0[2] = 1.0
    u = np.array([params.mass * params.gravity, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(rk4_step(state_derivative, 0.0, x0, u, 0.001, params), x0,
                               atol=1e-14)
