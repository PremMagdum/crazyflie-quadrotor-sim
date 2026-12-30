"""Tests for the loop transfer functions in quadsim/margins.py (step 7d).

The expected values are computed a DIFFERENT way from the one the functions are meant to use:
  - PID loops: numerically, from the saved 16-state linear plant (matlab/lqr_design.npz,
    with drag and motor lag; the step 6 model) and the controller equations written out in
    each function's docstring. A hand-built L(s) must agree with that model.
  - LQR loop: closing L must give back the closed-loop poles eig(A - B K); and the
    single-loop L must satisfy the MIMO identity
        1 + L_i(s) = det(I + L_full(s)) / det(I + L_full(s) with row and column i removed)
    where L_full(s) = K_v (sI - A)^-1 B_v is the 4 x 4 loop with every channel broken.
"""

import control
import numpy as np
import pytest

from quadsim.gains import load_pid_gains
from quadsim.margins import (lqr_loop, pid_altitude_loop, pid_roll_loop, pid_yaw_loop,
                             virtual_input_matrix)
from quadsim.params import load_vehicle
from quadsim.rotors import mixer

PARAMS = load_vehicle()
GAINS = load_pid_gains()
DESIGN = np.load("matlab/lqr_design.npz")
OMEGA_TRIM = DESIGN["omega_trim"]
FREQS = [0.05, 0.3, 1.0, 3.0, 10.0, 30.0, 100.0, 300.0]      # [rad/s]


def numeric_J():
    """J by central differences of the mixer (independent of virtual_input_matrix)."""
    J = np.zeros((4, 4))
    h = 1e-3
    for k in range(4):
        dw = np.zeros(4)
        dw[k] = h
        J[:, k] = (mixer(OMEGA_TRIM + dw, PARAMS) - mixer(OMEGA_TRIM - dw, PARAMS)) / (2 * h)
    return J


J_NUM = numeric_J()


def plant_response(channel, w):
    """The 16-state plant's response to a unit virtual input on `channel` at s = jw:
    a (16,) complex vector of state responses. Uses the step 6 numerical A and B."""
    A, B = DESIGN["A"], DESIGN["B"]
    s = 1j * w
    b = B @ np.linalg.solve(J_NUM, np.eye(4)[:, channel])
    return np.linalg.solve(s * np.eye(16) - A, b)


def evaluate(L, w):
    return complex(np.squeeze(L(1j * w)))


# --- J ------------------------------------------------------------------------------------

def test_virtual_input_matrix_is_the_linearised_mixer():
    J = virtual_input_matrix(PARAMS, OMEGA_TRIM)
    assert J.shape == (4, 4)
    assert np.allclose(J, J_NUM, rtol=1e-6, atol=1e-12)


# --- PID loops ------------------------------------------------------------------------------

def expected_roll(w, position_loop):
    x = plant_response(1, w)               # tau_x
    s = 1j * w
    y, phi, p = x[1], x[6], x[9]
    kp_p, _, kd_p = GAINS["rate"]["p"]
    k_phi = GAINS["attitude"]["phi"][0]
    kp_y, ki_y, kd_y = GAINS["position"]["y"]
    a_y = -(ki_y / s + kp_y + kd_y * s) * y
    phi_des = -a_y / PARAMS.gravity if position_loop else 0.0
    tau = kp_p * (k_phi * (phi_des - phi) - p) - kd_p * s * p
    return -tau


@pytest.mark.parametrize("position_loop", [True, False])
@pytest.mark.parametrize("w", FREQS)
def test_pid_roll_loop_matches_the_linear_model(position_loop, w):
    L = pid_roll_loop(GAINS, PARAMS, position_loop=position_loop)
    assert isinstance(L, control.TransferFunction)
    assert evaluate(L, w) == pytest.approx(expected_roll(w, position_loop), rel=1e-4)


@pytest.mark.parametrize("w", FREQS)
def test_pid_yaw_loop_matches_the_linear_model(w):
    x = plant_response(3, w)               # tau_z
    s = 1j * w
    psi, r = x[8], x[11]
    kp_r, _, kd_r = GAINS["rate"]["r"]
    k_psi = GAINS["attitude"]["psi"][0]
    expected = -(kp_r * (k_psi * (0.0 - psi) - r) - kd_r * s * r)
    L = pid_yaw_loop(GAINS, PARAMS)
    assert isinstance(L, control.TransferFunction)
    assert evaluate(L, w) == pytest.approx(expected, rel=1e-4)


@pytest.mark.parametrize("w", FREQS)
def test_pid_altitude_loop_matches_the_linear_model(w):
    x = plant_response(0, w)               # T
    s = 1j * w
    z = x[2]
    kp_z, ki_z, kd_z = GAINS["altitude"]
    expected = -(PARAMS.mass * (-(ki_z / s + kp_z + kd_z * s) * z))
    L = pid_altitude_loop(GAINS, PARAMS)
    assert isinstance(L, control.TransferFunction)
    assert evaluate(L, w) == pytest.approx(expected, rel=1e-4)


@pytest.mark.parametrize("make", [lambda: pid_roll_loop(GAINS, PARAMS, True),
                                  lambda: pid_roll_loop(GAINS, PARAMS, False),
                                  lambda: pid_yaw_loop(GAINS, PARAMS),
                                  lambda: pid_altitude_loop(GAINS, PARAMS)])
def test_pid_loops_close_stable(make):
    # The tuned cascade is stable, so closing each loop must give poles in the left half-plane.
    # minreal first: adding transfer functions (e.g. inner loop + position loop) does not
    # cancel common factors, which leaves pole-zero pairs (here at s = 0) that are not real.
    poles = control.poles(control.feedback(control.minreal(make(), verbose=False), 1))
    assert np.all(poles.real < 0)


# --- LQR loop -----------------------------------------------------------------------------

A_D, B_D, K = DESIGN["A_design"], DESIGN["B_design"], DESIGN["K"]


def full_loop(w):
    """L_full(jw) = K_v (jw I - A)^-1 B_v, every channel broken (4 x 4)."""
    K_v = J_NUM @ K
    B_v = B_D @ np.linalg.inv(J_NUM)
    return K_v @ np.linalg.solve(1j * w * np.eye(len(A_D)) - A_D, B_v)


@pytest.mark.parametrize("channel", [0, 1, 2, 3])
def test_lqr_loop_is_siso_state_space(channel):
    L = lqr_loop(A_D, B_D, K, J_NUM, channel)
    assert isinstance(L, control.StateSpace)
    assert L.ninputs == 1 and L.noutputs == 1 and L.nstates == A_D.shape[0]


@pytest.mark.parametrize("channel", [0, 1, 2, 3])
def test_closing_the_lqr_loop_gives_the_lqr_closed_loop_poles(channel):
    L = lqr_loop(A_D, B_D, K, J_NUM, channel)
    closed = np.sort_complex(control.poles(control.feedback(L, 1)))
    expected = np.sort_complex(np.linalg.eigvals(A_D - B_D @ K))
    assert np.allclose(closed, expected, rtol=1e-6, atol=1e-6)


@pytest.mark.parametrize("channel", [0, 1, 2, 3])
@pytest.mark.parametrize("w", FREQS)
def test_lqr_loop_matches_the_mimo_determinant_identity(channel, w):
    Lf = full_loop(w)
    keep = [k for k in range(4) if k != channel]
    ratio = np.linalg.det(np.eye(4) + Lf) / np.linalg.det(np.eye(3) + Lf[np.ix_(keep, keep)])
    L = lqr_loop(A_D, B_D, K, J_NUM, channel)
    assert 1 + evaluate(L, w) == pytest.approx(ratio, rel=1e-6)


def test_lqr_loop_does_not_change_its_inputs():
    A, B, Kc, Jc = A_D.copy(), B_D.copy(), K.copy(), J_NUM.copy()
    lqr_loop(A, B, Kc, Jc, 1)
    assert np.array_equal(A, A_D) and np.array_equal(B, B_D)
    assert np.array_equal(Kc, K) and np.array_equal(Jc, J_NUM)
