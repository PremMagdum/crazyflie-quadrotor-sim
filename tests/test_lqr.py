"""Step 6c tests: Bryson's rule and the LQR gain."""

import numpy as np
import pytest

from quadsim.controllers.lqr import bryson, lqr_gain
from quadsim.linearise import hover_model_analytic
from quadsim.params import load_vehicle


@pytest.fixture
def params():
    return load_vehicle()


# --- Bryson's rule -----------------------------------------------------------------------

def test_bryson_by_hand():
    np.testing.assert_allclose(bryson([2.0, 0.5]), np.diag([0.25, 4.0]))


def test_bryson_shape():
    assert bryson([1.0, 1.0, 1.0]).shape == (3, 3)


@pytest.mark.parametrize("bad", [[1.0, 0.0], [1.0, -0.5]])
def test_bryson_refuses_zero_or_negative(bad):
    with pytest.raises(ValueError):
        bryson(bad)


# --- the LQR gain on systems whose answer we know ----------------------------------------

def test_scalar_integrator():
    # x_dot = u.  CARE: 0 = q - P²/r, so P = √(qr) and K = P/r = √(q/r).  q = 4, r = 1: K = 2.
    K, P = lqr_gain(np.zeros((1, 1)), np.ones((1, 1)), np.array([[4.0]]), np.array([[1.0]]))
    np.testing.assert_allclose(K, [[2.0]], atol=1e-10)
    np.testing.assert_allclose(P, [[2.0]], atol=1e-10)


def test_double_integrator():
    # x_ddot = u, Q = I, R = 1: the textbook answer is K = [1, √3].
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    K, _ = lqr_gain(A, B, np.eye(2), np.eye(1))
    np.testing.assert_allclose(K, [[1.0, np.sqrt(3.0)]], atol=1e-10)


def test_cheaper_input_gives_bigger_gain():
    # Make effort cheaper (smaller R) and the LQR uses more of it.
    A, B = np.zeros((1, 1)), np.ones((1, 1))
    K_dear, _ = lqr_gain(A, B, np.eye(1), np.array([[10.0]]))
    K_cheap, _ = lqr_gain(A, B, np.eye(1), np.array([[0.1]]))
    assert K_cheap[0, 0] > K_dear[0, 0]


def test_inputs_are_not_changed():
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    Q, R = np.eye(2), np.eye(1)
    copies = [M.copy() for M in (A, B, Q, R)]
    lqr_gain(A, B, Q, R)
    for M, M0 in zip((A, B, Q, R), copies):
        np.testing.assert_array_equal(M, M0)


# --- the quadrotor about hover (identity weights: tests the plumbing, not a design) -------

def test_hover_gain_shape(params):
    A, B = hover_model_analytic(params)
    K, P = lqr_gain(A, B, np.eye(12), np.eye(4))
    assert K.shape == (4, 12) and P.shape == (12, 12)


def test_hover_riccati_equation_holds(params):
    A, B = hover_model_analytic(params)
    Q, R = np.eye(12), np.eye(4)
    K, P = lqr_gain(A, B, Q, R)
    residual = A.T @ P + P @ A - P @ B @ np.linalg.solve(R, B.T @ P) + Q
    assert np.abs(residual).max() < 1e-8 * max(1.0, np.abs(P).max())
    np.testing.assert_allclose(K, np.linalg.solve(R, B.T @ P), rtol=1e-10, atol=1e-12)


def test_hover_P_is_symmetric_positive_definite(params):
    A, B = hover_model_analytic(params)
    _, P = lqr_gain(A, B, np.eye(12), np.eye(4))
    np.testing.assert_allclose(P, P.T, atol=1e-9 * np.abs(P).max())
    assert np.linalg.eigvalsh((P + P.T) / 2).min() > 0


def test_hover_closed_loop_is_stable(params):
    A, B = hover_model_analytic(params)
    K, _ = lqr_gain(A, B, np.eye(12), np.eye(4))
    assert np.linalg.eigvals(A - B @ K).real.max() < 0
