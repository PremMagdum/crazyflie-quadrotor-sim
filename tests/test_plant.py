"""Step 2c tests: motor lag and the 16-state plant."""

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from quadsim.dynamics import state_derivative
from quadsim.integrator import rk4_step
from quadsim.params import load_vehicle
from quadsim.plant import plant_derivative
from quadsim.rotors import inverse_mixer, mixer, motor_derivative


@pytest.fixture
def params():
    return load_vehicle()


# --- motor lag ---------------------------------------------------------------------------

def test_motor_at_its_command_does_not_change(params):
    w = np.array([1000.0, 1500.0, 2000.0, 2500.0])
    np.testing.assert_allclose(motor_derivative(w, w, params), np.zeros(4), atol=1e-12)


def test_motor_derivative_value(params):
    # 1000 rad/s below the command: omega_dot = 1000 / 0.06466 = 15465.6 rad/s^2 on each rotor.
    w = np.full(4, 1000.0)
    w_cmd = np.full(4, 2000.0)
    np.testing.assert_allclose(motor_derivative(w, w_cmd, params),
                               np.full(4, 1000.0 / params.motor_time_constant), rtol=1e-12)


def test_motor_step_response_63_and_95_percent(params):
    # Spin-up from 1000 to a 2000 rad/s command. Exact: w(t) = 2000 - 1000 exp(-t / tau),
    # so 63.2 % of the change after tau and 95.0 % after 3 tau.
    tau = params.motor_time_constant
    dt = tau / 100
    w, w_cmd = np.full(4, 1000.0), np.full(4, 2000.0)
    f = lambda t, w, u, p: motor_derivative(w, u, p)   # noqa: E731  (a one-line function)
    for step in range(1, 301):
        w = rk4_step(f, 0.0, w, w_cmd, dt, params)
        if step == 100:
            np.testing.assert_allclose(w, 2000 - 1000 * np.exp(-1), rtol=1e-9)
    np.testing.assert_allclose(w, 2000 - 1000 * np.exp(-3), rtol=1e-9)


# --- the 16-state plant -------------------------------------------------------------------------

def test_plant_derivative_shape(params):
    x = np.zeros(16)
    assert np.shape(plant_derivative(0.0, x, np.zeros(4), params)) == (16,)


def test_plant_combines_body_and_motors(params):
    # First 12: the rigid body driven by the ACTUAL rotor speeds. Last 4: the motor lag.
    rng = np.random.default_rng(seed=6)
    x = np.concatenate([rng.uniform(-0.5, 0.5, size=12), rng.uniform(1500, 2500, size=4)])
    w_cmd = rng.uniform(1500, 2500, size=4)
    xdot = plant_derivative(0.0, x, w_cmd, params)
    np.testing.assert_allclose(xdot[:12], state_derivative(0.0, x[:12], mixer(x[12:], params),
                                                           params), rtol=1e-12, atol=1e-15)
    np.testing.assert_allclose(xdot[12:], motor_derivative(x[12:], w_cmd, params), rtol=1e-12)


def test_hover_trim_is_an_equilibrium(params):
    # Rotors at the hover speed and commanded to stay there: nothing changes.
    w_hover = inverse_mixer(np.array([params.mass * params.gravity, 0, 0, 0]), params)
    x = np.zeros(16)
    x[2] = 1.0
    x[12:] = w_hover
    np.testing.assert_allclose(plant_derivative(0.0, x, w_hover, params), np.zeros(16),
                               atol=1e-10)


def test_rk4_on_plant_agrees_with_solve_ivp(params):
    # Spin-up from below hover with slightly uneven commands: body and motors change together.
    # The whole 16-state plant must still integrate accurately with RK4 at dt = 1 ms.
    x0 = np.zeros(16)
    x0[2] = 1.0
    x0[12:] = 1800.0
    w_cmd = np.array([1905.0, 1900.0, 1898.0, 1903.0])   # 2-5 rad/s apart: still tilts ~35 deg in 1 s (no control)
    t_end, dt = 1.0, 1e-3
    x = x0.copy()
    for i in range(round(t_end / dt)):
        x = rk4_step(plant_derivative, i * dt, x, w_cmd, dt, params)
    ref = solve_ivp(lambda t, y: plant_derivative(t, y, w_cmd, params), (0.0, t_end), x0,
                    method="DOP853", rtol=1e-12, atol=1e-12).y[:, -1]
    np.testing.assert_allclose(x[:12], ref[:12], atol=1e-9)
    np.testing.assert_allclose(x[12:], ref[12:], rtol=1e-11)


# --- Step 2d: hover trim -------------------------------------------------------------------

from quadsim.plant import hover_trim  # noqa: E402


def test_hover_trim_shapes(params):
    x_trim, omega_trim = hover_trim(params)
    assert np.shape(x_trim) == (16,)
    assert np.shape(omega_trim) == (4,)


def test_hover_trim_values(params):
    # Each rotor at sqrt(m g / (4 k_T)) = 1900.86 rad/s, level and at rest at the given position.
    x_trim, omega_trim = hover_trim(params, position=(0.5, -1.0, 2.0))
    np.testing.assert_allclose(omega_trim, np.full(4, 1900.8576139491058), rtol=1e-10)
    np.testing.assert_allclose(x_trim[0:3], [0.5, -1.0, 2.0])
    np.testing.assert_allclose(x_trim[3:12], np.zeros(9))
    np.testing.assert_allclose(x_trim[12:], omega_trim)


def test_hover_trim_is_equilibrium_of_plant(params):
    x_trim, omega_trim = hover_trim(params)
    np.testing.assert_allclose(plant_derivative(0.0, x_trim, omega_trim, params), np.zeros(16),
                               atol=1e-10)
