"""Step 6d tests: the LQR controller (estimators, error state, saturation, closed loop)."""

import math

import numpy as np
import pytest

from quadsim.controllers.lqr import LQRController
from quadsim.lqr_weights import load_lqr_weights
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.sim import simulate
from tools.lqr_design import design

DT = 0.002


@pytest.fixture(scope="module")
def setup():
    params = load_vehicle()
    # these tests are for the plain 16-state LQR, whatever the committed file says about LQI
    d = design(params, {**load_lqr_weights(), "integral_limits": None})
    return params, d["K"], d["omega_trim"], d["x_trim"]


def make(setup, setpoint=((0.0, 0.0, 1.0), 0.0), tau_f=0.0, e_max=10.0, K=None):
    params, K0, w0, _ = setup
    pos, yaw = np.array(setpoint[0], dtype=float), setpoint[1]
    return LQRController(K0 if K is None else K, w0, params, lambda t: (pos, yaw), DT,
                         velocity_filter_tau=tau_f, position_error_max=e_max)


def hover_state(setup, position=(0.0, 0.0, 1.0), yaw=0.0):
    x = setup[3].copy()
    x[:3] = position
    x[8] = yaw
    return x


def expected(setup, dx):
    params, K, w0, _ = setup
    return np.clip(w0 - K @ dx, params.omega_min, params.omega_max)


# --- basics -------------------------------------------------------------------------------

def test_hover_at_setpoint_gives_trim(setup):
    out = make(setup)(0.0, hover_state(setup))
    assert out.shape == (4,)
    np.testing.assert_allclose(out, setup[2], atol=1e-9)


def test_state_is_not_changed(setup):
    x = hover_state(setup, (0.1, 0.0, 1.0))
    x0 = x.copy()
    make(setup)(0.0, x)
    np.testing.assert_array_equal(x, x0)


def test_setpoint_fn_gets_the_time(setup):
    params, K, w0, _ = setup
    seen = []
    c = LQRController(K, w0, params, lambda t: (seen.append(t) or np.array([0, 0, 1.0]), 0.0),
                      DT, velocity_filter_tau=0.0, position_error_max=10.0)
    c(0.25, hover_state(setup))
    assert seen == [0.25]


def test_true_velocity_and_rotor_speeds_are_never_read(setup):
    # Same measured position/angles/rates, garbage in x[3:6] and x[12:16]: same commands.
    c1, c2 = make(setup), make(setup)
    rng = np.random.default_rng(0)
    for k in range(5):
        x = hover_state(setup, (0.01 * k, -0.005 * k, 1.0 + 0.002 * k))
        x[6:12] = rng.normal(scale=0.01, size=6)
        junk = x.copy()
        junk[3:6] = rng.normal(size=3) * 5
        junk[12:16] = rng.uniform(0, 3000, size=4)
        np.testing.assert_array_equal(c1(k * DT, x), c2(k * DT, junk))


# --- the linear law on the first call (v_hat = 0, omega_hat = trim) ------------------------

def test_first_call_is_the_linear_law(setup):
    x = hover_state(setup, (0.03, -0.02, 1.01))
    x[6:12] = [0.01, -0.02, 0.0, 0.1, -0.05, 0.02]   # psi = 0: rotation is tested separately
    dx = np.zeros(16)
    dx[:3] = [0.03, -0.02, 0.01]
    dx[6:12] = x[6:12]
    np.testing.assert_allclose(make(setup)(0.0, x), expected(setup, dx), rtol=1e-12, atol=1e-9)


def test_position_error_is_clipped_per_axis(setup):
    far = make(setup, e_max=0.3)(0.0, hover_state(setup, (5.0, -0.1, 1.0)))
    dx = np.zeros(16)
    dx[:2] = [0.3, -0.1]
    np.testing.assert_allclose(far, expected(setup, dx), rtol=1e-12, atol=1e-9)


def test_yaw_error_is_wrapped(setup):
    meas = math.radians(-179.0)
    x = hover_state(setup, yaw=meas)
    a = make(setup, setpoint=((0, 0, 1.0), math.radians(179.0)))(0.0, x)
    b = make(setup, setpoint=((0, 0, 1.0), math.radians(-181.0)))(0.0, x)
    np.testing.assert_allclose(a, b, atol=1e-9)
    dx = np.zeros(16)
    dx[8] = math.radians(2.0)            # -179 - 179 = -358 deg, wrapped: +2 deg
    np.testing.assert_allclose(a, expected(setup, dx), atol=1e-6)


def test_position_error_is_rotated_into_the_heading_frame(setup):
    # Facing +y (psi = 90 deg), an error of +1 cm in inertial x is -1 cm along body y.
    yaw = math.pi / 2
    out = make(setup, setpoint=((0, 0, 1.0), yaw))(0.0, hover_state(setup, (0.01, 0, 1.0), yaw))
    dx = np.zeros(16)
    dx[:2] = [0.0, -0.01]
    np.testing.assert_allclose(out, expected(setup, dx), atol=1e-6)


def test_output_is_saturated(setup):
    out = make(setup, e_max=100.0)(0.0, hover_state(setup, (0.0, 0.0, -50.0)))
    params = setup[0]
    assert np.all(out <= params.omega_max) and np.all(out >= params.omega_min)
    assert np.any(out == params.omega_max)


# --- the estimators -------------------------------------------------------------------------

@pytest.mark.parametrize("tau_f", [0.0, 0.02])
def test_velocity_estimate(setup, tau_f):
    v = np.array([0.3, -0.2, 0.1])
    c = make(setup, tau_f=tau_f)
    alpha = 1.0 if tau_f == 0 else 1 - math.exp(-DT / tau_f)
    for k in range(10):
        c(k * DT, hover_state(setup, np.array([0, 0, 1.0]) + v * k * DT))
        np.testing.assert_allclose(c.v_hat, v * (1 - (1 - alpha) ** k), atol=1e-9)


def test_velocity_estimate_rotated_and_used(setup):
    # Second call, moving at +0.1 m/s in x, no filter, psi = 0: dx has vx = 0.1 (and x = 0.0002).
    c = make(setup)
    c(0.0, hover_state(setup))
    out = c(DT, hover_state(setup, (0.1 * DT, 0, 1.0)))
    dx = np.zeros(16)
    dx[0] = 0.1 * DT
    dx[3] = 0.1
    # omega_hat after the first call's trim command is still trim, so the rotor error is 0
    np.testing.assert_allclose(out, expected(setup, dx), rtol=1e-9, atol=1e-6)


def test_rotor_speed_estimate_runs_the_motor_model(setup):
    params = setup[0]
    c = make(setup)
    cmd1 = c(0.0, hover_state(setup, (0.05, 0.0, 0.98)))
    np.testing.assert_allclose(c.omega_hat, setup[2])          # first call: trim, no update
    c(DT, hover_state(setup, (0.05, 0.0, 0.98)))
    a = math.exp(-DT / params.motor_time_constant)
    np.testing.assert_allclose(c.omega_hat, cmd1 + (setup[2] - cmd1) * a, rtol=1e-12)


def test_rotor_estimate_uses_the_clipped_command(setup):
    params = setup[0]
    c = make(setup, e_max=100.0)
    cmd1 = c(0.0, hover_state(setup, (0.0, 0.0, -50.0)))     # saturated
    c(DT, hover_state(setup, (0.0, 0.0, -50.0)))
    a = math.exp(-DT / params.motor_time_constant)
    np.testing.assert_allclose(c.omega_hat, cmd1 + (setup[2] - cmd1) * a, rtol=1e-12)
    assert np.all(c.omega_hat <= params.omega_max)


def test_reset_forgets_everything(setup):
    c = make(setup, tau_f=0.02)
    first = c(0.0, hover_state(setup, (0.05, 0, 1.0)))
    for k in range(1, 5):
        c(k * DT, hover_state(setup, (0.05 + 0.01 * k, 0, 1.0)))
    c.reset()
    np.testing.assert_allclose(c(0.0, hover_state(setup, (0.05, 0, 1.0))), first, rtol=1e-12)
    np.testing.assert_allclose(c.v_hat, 0.0)


# --- closed loop on the nonlinear 16-state plant (perfect sensing, no effects) -----------

def closed_loop(setup, position, yaw, t_end=5.0):
    params, _, _, _ = setup
    x0, _ = hover_trim(params)
    c = make(setup, setpoint=(position, yaw), tau_f=0.0, e_max=0.3)
    return simulate(x0, c, params, t_end)


def test_closed_loop_position_step(setup):
    t, X, _ = closed_loop(setup, (1.0, 0.0, 1.0), 0.0)
    assert np.all(np.isfinite(X))
    assert abs(X[-1, 0] - 1.0) < 0.02 and abs(X[-1, 2] - 1.0) < 0.02
    assert np.abs(X[:, 6:8]).max() < math.radians(45)


def test_closed_loop_altitude_step(setup):
    t, X, _ = closed_loop(setup, (0.0, 0.0, 2.0), 0.0)
    assert abs(X[-1, 2] - 2.0) < 0.02


def test_closed_loop_yaw_step_holds_position(setup):
    t, X, _ = closed_loop(setup, (0.0, 0.0, 1.0), math.radians(30))
    assert abs(X[-1, 8] - math.radians(30)) < math.radians(1)
    assert np.abs(X[:, :2]).max() < 0.05 and abs(X[-1, 2] - 1.0) < 0.02
