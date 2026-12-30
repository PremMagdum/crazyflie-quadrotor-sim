"""Step 6 tests: integral action (LQI): augmentation, the controller's integrators, closed loop."""

import math
from dataclasses import replace

import numpy as np
import pytest

from quadsim.controllers.lqr import LQRController, lqr_gain
from quadsim.linearise import augment_with_integrators, pbh_controllable
from quadsim.lqr_weights import load_lqr_weights, weight_matrices
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.sim import simulate
from tools.lqr_design import design

DT = 0.002
L_INT = 0.1          # Bryson limit for the integral states in these tests [m s]
BAND = 0.2           # integration band in these tests [m]


# --- augmentation ---------------------------------------------------------------------------

def test_augment_shapes_and_blocks():
    rng = np.random.default_rng(0)
    A, B = rng.normal(size=(5, 5)), rng.normal(size=(5, 2))
    Aa, Ba = augment_with_integrators(A, B, [0, 3])
    assert Aa.shape == (7, 7) and Ba.shape == (7, 2)
    np.testing.assert_array_equal(Aa[:5, :5], A)
    np.testing.assert_array_equal(Aa[:, 5:], 0.0)
    expected_S = np.zeros((2, 5))
    expected_S[0, 0] = expected_S[1, 3] = 1.0
    np.testing.assert_array_equal(Aa[5:, :5], expected_S)
    np.testing.assert_array_equal(Ba[:5], B)
    np.testing.assert_array_equal(Ba[5:], 0.0)


def test_augment_does_not_change_inputs():
    A, B = np.eye(3), np.ones((3, 1))
    augment_with_integrators(A, B, [1])
    np.testing.assert_array_equal(A, np.eye(3))
    np.testing.assert_array_equal(B, np.ones((3, 1)))


def test_integrator_on_a_double_integrator():
    # x_ddot = u, plus zeta = integral of x: states [x, v, zeta]
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    Aa, Ba = augment_with_integrators(A, B, [0])
    np.testing.assert_array_equal(Aa, [[0, 1, 0], [0, 0, 0], [1, 0, 0]])
    np.testing.assert_array_equal(Ba, [[0], [1], [0]])
    assert pbh_controllable(Aa, Ba)


# --- the 19-state design ----------------------------------------------------------------------

@pytest.fixture(scope="module")
def lqi():
    params = load_vehicle()
    w = {**load_lqr_weights(), "integral_limits": None}   # 16-state weights; L_INT added below
    d = design(params, w)          # the 16-state design: A, B, trim
    Aa, Ba = augment_with_integrators(d["A"], d["B"], [0, 1, 2])
    Q16, R = weight_matrices(w)
    Q = np.zeros((19, 19))
    Q[:16, :16] = Q16
    Q[16:, 16:] = np.eye(3) / L_INT ** 2
    K, _ = lqr_gain(Aa, Ba, Q, R)
    return params, K, d["omega_trim"], d["x_trim"], Aa, Ba


def test_augmented_model_is_controllable(lqi):
    _, _, _, _, Aa, Ba = lqi
    assert pbh_controllable(Aa, Ba)


def test_lqi_closed_loop_is_stable(lqi):
    _, K, _, _, Aa, Ba = lqi
    assert K.shape == (4, 19)
    assert np.linalg.eigvals(Aa - Ba @ K).real.max() < 0


# --- the controller's integrators -------------------------------------------------------------

def make(lqi, target=(0.0, 0.0, 1.0), yaw=0.0, e_max=0.3, band=BAND):
    params, K, w0, _, _, _ = lqi
    tgt = np.array(target, dtype=float)
    return LQRController(K, w0, params, lambda t: (tgt, yaw), DT, velocity_filter_tau=0.0,
                         position_error_max=e_max, integral_band=band)


def state(lqi, position=(0.0, 0.0, 1.0), yaw=0.0):
    x = lqi[3].copy()
    x[:3] = position
    x[8] = yaw
    return x


def test_zeta_starts_at_zero_and_first_call_is_the_linear_law(lqi):
    params, K, w0, _, _, _ = lqi
    c = make(lqi)
    np.testing.assert_array_equal(c.zeta, np.zeros(3))
    out = c(0.0, state(lqi, (0.05, -0.02, 1.01)))
    dx = np.zeros(19)
    dx[:3] = [0.05, -0.02, 0.01]
    np.testing.assert_allclose(out, np.clip(w0 - K @ dx, params.omega_min, params.omega_max),
                               rtol=1e-12, atol=1e-9)


def test_zeta_integrates_the_error_after_the_command(lqi):
    params, K, w0, _, _, _ = lqi
    e = np.array([0.05, -0.02, 0.01])
    c = make(lqi)
    c(0.0, state(lqi, (0.05, -0.02, 1.01)))
    np.testing.assert_allclose(c.zeta, e * DT, atol=1e-15)
    # the second call uses that zeta (and the rotor estimate, which has moved off trim)
    out = c(DT, state(lqi, (0.05, -0.02, 1.01)))
    dx = np.zeros(19)
    dx[:3] = e
    dx[12:16] = c.omega_hat - w0
    dx[16:] = e * DT
    np.testing.assert_allclose(out, np.clip(w0 - K @ dx, params.omega_min, params.omega_max),
                               rtol=1e-12, atol=1e-9)
    np.testing.assert_allclose(c.zeta, e * 2 * DT, atol=1e-15)


def test_zeta_only_integrates_inside_the_band(lqi):
    c = make(lqi, band=0.1)
    c(0.0, state(lqi, (0.25, 0.05, 1.0)))            # x error outside the band, y inside
    np.testing.assert_allclose(c.zeta, [0.0, 0.05 * DT, 0.0], atol=1e-15)


def test_zeta_uses_the_clipped_error(lqi):
    c = make(lqi, e_max=0.3, band=math.inf)
    c(0.0, state(lqi, (0.0, 0.0, 1.0 + 0.2)))       # inside the clip
    c2 = make(lqi, e_max=0.1, band=math.inf)
    c2(0.0, state(lqi, (0.0, 0.0, 1.0 + 0.2)))      # clipped to 0.1
    assert c.zeta[2] == pytest.approx(0.2 * DT)
    # c2's command may saturate; if it did not, zeta saw the clipped error
    if c2.zeta[2] != 0.0:
        assert c2.zeta[2] == pytest.approx(0.1 * DT)


def test_no_integration_while_saturated(lqi):
    c = make(lqi, e_max=100.0, band=math.inf)
    out = c(0.0, state(lqi, (0.0, 0.0, -50.0)))
    params = lqi[0]
    assert np.any(out == params.omega_max) or np.any(out == params.omega_min)
    np.testing.assert_array_equal(c.zeta, np.zeros(3))


def test_zeta_is_inertial_and_rotated_into_the_heading_frame(lqi):
    params, K, w0, _, _, _ = lqi
    yaw = math.pi / 2
    c = make(lqi, yaw=yaw)
    c(0.0, state(lqi, (0.01, 0.0, 1.0), yaw))
    np.testing.assert_allclose(c.zeta, [0.01 * DT, 0.0, 0.0], atol=1e-15)   # inertial frame
    out = c(DT, state(lqi, (0.01, 0.0, 1.0), yaw))
    dx = np.zeros(19)
    dx[:2] = [0.0, -0.01]                 # position error, heading frame
    dx[12:16] = c.omega_hat - w0          # rotor estimate has moved off trim after call 1
    dx[16:18] = [0.0, -0.01 * DT]         # zeta, heading frame
    np.testing.assert_allclose(out, np.clip(w0 - K @ dx, params.omega_min, params.omega_max),
                               atol=1e-6)


def test_reset_clears_zeta(lqi):
    c = make(lqi)
    for k in range(5):
        c(k * DT, state(lqi, (0.05, 0.0, 1.0)))
    c.reset()
    np.testing.assert_array_equal(c.zeta, np.zeros(3))


# --- closed loop on the nonlinear plant: the offset goes away ----------------------------------

@pytest.mark.parametrize("mass", [1.2, 0.8])
def test_mass_mismatch_leaves_no_height_offset(lqi, mass):
    params = lqi[0]
    plant = replace(params, mass=params.mass * mass)
    x0, _ = hover_trim(plant)
    t, X, _ = simulate(x0, make(lqi, target=(0.0, 0.0, 2.0)), plant, 8.0)
    assert np.all(np.isfinite(X))
    assert abs(X[-1, 2] - 2.0) < 0.02
