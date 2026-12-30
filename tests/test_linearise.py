"""Step 6a tests: numerical Jacobian and the analytic hover model."""

import numpy as np
import pytest

from quadsim.dynamics import state_derivative
from quadsim.linearise import hover_model_analytic, numerical_jacobian
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim, plant_derivative


@pytest.fixture
def params():
    return load_vehicle()


def body_f(params):
    """The 12-state rigid body as f(x, u), still air."""
    return lambda x, u: state_derivative(0.0, x, u, params)


def hover_point(params, position=(0.0, 0.0, 1.0)):
    """12-state hover state and its input [T, tau_x, tau_y, tau_z]."""
    x0 = np.zeros(12)
    x0[:3] = position
    u0 = np.array([params.mass * params.gravity, 0.0, 0.0, 0.0])
    return x0, u0


# --- the Jacobian on functions whose answer we know --------------------------------------

def test_linear_function_gives_its_own_matrices():
    # For f = M x + N u the Jacobians are exactly M and N, at any point.
    rng = np.random.default_rng(0)
    M = rng.normal(size=(5, 5))
    N = rng.normal(size=(5, 2))
    f = lambda x, u: M @ x + N @ u
    A, B = numerical_jacobian(f, rng.normal(size=5), rng.normal(size=2))
    np.testing.assert_allclose(A, M, atol=1e-8)
    np.testing.assert_allclose(B, N, atol=1e-8)


def test_shapes():
    f = lambda x, u: x * u[0]   # n = 3, m = 1
    A, B = numerical_jacobian(f, np.ones(3), np.ones(1))
    assert A.shape == (3, 3)
    assert B.shape == (3, 1)


@pytest.mark.parametrize("theta0", [0.0, 0.3, np.pi])
def test_damped_pendulum(theta0):
    # theta_ddot = -(g/L) sin(theta) - b theta_dot + u.  By hand:
    # A = [[0, 1], [-(g/L) cos(theta0), -b]],  B = [[0], [1]].
    g_over_L, b = 9.81 / 0.5, 0.2
    f = lambda x, u: np.array([x[1], -g_over_L * np.sin(x[0]) - b * x[1] + u[0]])
    A, B = numerical_jacobian(f, np.array([theta0, 0.0]), np.array([0.0]))
    np.testing.assert_allclose(A, [[0.0, 1.0], [-g_over_L * np.cos(theta0), -b]], atol=1e-6)
    np.testing.assert_allclose(B, [[0.0], [1.0]], atol=1e-8)


def test_operating_point_is_not_changed():
    # A common bug: nudging x0 in place and forgetting to put it back.
    f = lambda x, u: np.array([x[0] ** 2 + u[0], x[1]])
    x0 = np.array([1.0, 2.0])
    u0 = np.array([3.0])
    numerical_jacobian(f, x0, u0)
    np.testing.assert_array_equal(x0, [1.0, 2.0])
    np.testing.assert_array_equal(u0, [3.0])


# --- the quadrotor about hover ---------------------------------------------------------

def test_hover_is_an_equilibrium(params):
    x0, u0 = hover_point(params)
    np.testing.assert_allclose(body_f(params)(x0, u0), np.zeros(12), atol=1e-12)


def test_numerical_matches_analytic_hover_model(params):
    x0, u0 = hover_point(params)
    A_num, B_num = numerical_jacobian(body_f(params), x0, u0)
    A_an, B_an = hover_model_analytic(params)
    assert A_an.shape == (12, 12) and B_an.shape == (12, 4)
    # B has entries up to ~6e4 (1/inertia) and ~36 (1/mass): compare relative to the largest.
    np.testing.assert_allclose(A_num, A_an, atol=1e-6 * np.abs(A_an).max())
    np.testing.assert_allclose(B_num, B_an, atol=1e-6 * np.abs(B_an).max())


def test_hover_model_does_not_depend_on_position(params):
    # Nothing in the physics depends on where you are, so A and B shouldn't either.
    f = body_f(params)
    A1, B1 = numerical_jacobian(f, *hover_point(params, (0.0, 0.0, 1.0)))
    A2, B2 = numerical_jacobian(f, *hover_point(params, (3.0, -2.0, 10.0)))
    np.testing.assert_allclose(A1, A2, atol=1e-6)
    np.testing.assert_allclose(B1, B2, atol=1e-6 * np.abs(B1).max())


def test_16_state_body_block_matches_12_state(params):
    # With the rotors at their trim speed, the rigid-body part of the 16-state A must be the
    # 12-state A: the rotors only enter through the thrust and torques they make.
    x16, w_trim = hover_trim(params)
    A16, B16 = numerical_jacobian(lambda x, u: plant_derivative(0.0, x, u, params), x16, w_trim)
    A12, _ = numerical_jacobian(body_f(params), *hover_point(params))
    assert A16.shape == (16, 16) and B16.shape == (16, 4)
    np.testing.assert_allclose(A16[:12, :12], A12, atol=1e-6)


# --- step 6b: controllability ------------------------------------------------------------

from quadsim.linearise import controllability_matrix  # noqa: E402


def test_controllability_matrix_shape():
    A = np.zeros((5, 5))
    B = np.ones((5, 2))
    assert controllability_matrix(A, B).shape == (5, 10)


def test_double_integrator_by_hand():
    # x_ddot = u.  A = [[0, 1], [0, 0]], B = [[0], [1]], so AB = [[1], [0]]
    # and C = [B, AB] = [[0, 1], [1, 0]]: rank 2, controllable.
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    C = controllability_matrix(A, B)
    np.testing.assert_array_equal(C, [[0.0, 1.0], [1.0, 0.0]])
    assert np.linalg.matrix_rank(C) == 2


def test_blocks_are_in_order():
    # Column block k must be A^k B, with k = 0 first.
    rng = np.random.default_rng(1)
    A = rng.normal(size=(4, 4))
    B = rng.normal(size=(4, 2))
    C = controllability_matrix(A, B)
    for k in range(4):
        np.testing.assert_allclose(C[:, 2 * k:2 * k + 2], np.linalg.matrix_power(A, k) @ B,
                                   atol=1e-10)


def test_uncontrollable_system_is_caught():
    # Two separate integrators, but the input only reaches the first: rank 1.
    A = np.zeros((2, 2))
    B = np.array([[1.0], [0.0]])
    assert np.linalg.matrix_rank(controllability_matrix(A, B)) == 1


def test_inputs_are_not_changed():
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    controllability_matrix(A, B)
    np.testing.assert_array_equal(A, [[0.0, 1.0], [0.0, 0.0]])
    np.testing.assert_array_equal(B, [[0.0], [1.0]])


def test_hover_model_is_controllable(params):
    A, B = hover_model_analytic(params)
    assert np.linalg.matrix_rank(controllability_matrix(A, B)) == 12


def test_hover_model_without_yaw_torque_loses_yaw(params):
    # Without tau_z nothing can turn the vehicle about z: psi and r are unreachable, rank 10.
    A, B = hover_model_analytic(params)
    assert np.linalg.matrix_rank(controllability_matrix(A, B[:, :3])) == 10


# --- PBH test ----------------------------------------------------------------------------

from quadsim.linearise import pbh_controllable  # noqa: E402


def test_pbh_agrees_on_small_systems():
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    assert pbh_controllable(A, np.array([[0.0], [1.0]]))
    assert not pbh_controllable(np.zeros((2, 2)), np.array([[1.0], [0.0]]))


def test_pbh_hover_12_state(params):
    A, B = hover_model_analytic(params)
    assert pbh_controllable(A, B)
    assert not pbh_controllable(A, B[:, :3])     # no yaw torque: psi and r unreachable


def test_pbh_16_state_where_the_kalman_test_fails(params):
    x16, w_trim = hover_trim(params)
    A, B = numerical_jacobian(lambda x, u: plant_derivative(0.0, x, u, params), x16, w_trim)
    assert pbh_controllable(A, B)
