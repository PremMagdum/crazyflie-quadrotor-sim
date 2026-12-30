"""Step 1 tests: rigid-body dynamics.

Step 1a: the rotation matrix. More tests are added as each piece of step 1 is written.
"""

import numpy as np

from quadsim.dynamics import rotation_matrix

DEG = np.pi / 180  # multiply degrees by this to get radians


# --- Step 1a: rotation matrix ---------------------------------------------------------

def test_zero_angles_give_identity():
    # No rotation: body and inertial frames line up.
    np.testing.assert_allclose(rotation_matrix(0.0, 0.0, 0.0), np.eye(3), atol=1e-12)


def test_rotation_matrix_is_orthonormal():
    # Every rotation matrix satisfies R^T R = I and det(R) = +1.
    rng = np.random.default_rng(seed=0)  # seeded: same "random" angles every run
    for _ in range(20):
        phi, theta, psi = rng.uniform(-np.pi, np.pi, size=3)
        R = rotation_matrix(phi, theta, psi)
        assert R.shape == (3, 3)
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
        assert np.isclose(np.linalg.det(R), 1.0)


def test_yaw_90_points_nose_along_inertial_y():
    # Yaw +90 deg (turn left): body x (the nose) now points along inertial +y.
    R = rotation_matrix(0.0, 0.0, 90 * DEG)
    np.testing.assert_allclose(R @ [1, 0, 0], [0, 1, 0], atol=1e-12)


def test_positive_pitch_puts_nose_down():
    theta = 30 * DEG
    R = rotation_matrix(0.0, theta, 0.0)
    np.testing.assert_allclose(R @ [1, 0, 0], [np.cos(theta), 0, -np.sin(theta)], atol=1e-12)


def test_positive_roll_tilts_thrust_to_the_right():
    # Body z (the thrust direction) tilts towards inertial -y (the right) for positive roll.
    phi = 30 * DEG
    R = rotation_matrix(phi, 0.0, 0.0)
    np.testing.assert_allclose(R @ [0, 0, 1], [0, -np.sin(phi), np.cos(phi)], atol=1e-12)


def test_order_is_yaw_then_pitch_then_roll():
    # The full matrix must equal the three single-axis rotations multiplied in ZYX order.
    phi, theta, psi = 20 * DEG, -35 * DEG, 110 * DEG
    combined = (rotation_matrix(0.0, 0.0, psi)
                @ rotation_matrix(0.0, theta, 0.0)
                @ rotation_matrix(phi, 0.0, 0.0))
    np.testing.assert_allclose(rotation_matrix(phi, theta, psi), combined, atol=1e-12)


# --- Step 1b: Euler-angle rates ---------------------------------------------------------

from quadsim.dynamics import euler_rates  # noqa: E402  (kept next to the 1b tests)


def skew(w):
    """The matrix [w x]: skew(w) @ v equals np.cross(w, v)."""
    p, q, r = w
    return np.array([[0.0, -r, q],
                     [r, 0.0, -p],
                     [-q, p, 0.0]])


def test_level_attitude_rates_are_equal():
    # Level (phi = theta = 0): body axes and Euler axes line up, so the rates are the same.
    np.testing.assert_allclose(euler_rates(0.0, 0.0, 0.1, -0.2, 0.3), [0.1, -0.2, 0.3],
                               atol=1e-12)


def test_euler_rates_returns_shape_3():
    assert np.shape(euler_rates(0.1, 0.2, 0.3, 0.4, 0.5)) == (3,)


def test_euler_rates_match_rotation_matrix_kinematics():
    # Independent check that does not use the formula. For R (body -> inertial) and body
    # rates w, the rotation matrix changes as  dR/dt = R @ skew(w).
    # So: move the Euler angles a tiny step along the rates euler_rates() returns, and the
    # change in rotation_matrix must match R @ skew(w). Central difference, step h.
    rng = np.random.default_rng(seed=1)
    h = 1e-6
    for _ in range(20):
        phi, psi = rng.uniform(-np.pi, np.pi, size=2)
        theta = rng.uniform(-80 * DEG, 80 * DEG)   # stay away from gimbal lock
        w = rng.uniform(-2.0, 2.0, size=3)         # body rates p, q, r [rad/s]
        eta = np.array([phi, theta, psi])
        eta_dot = euler_rates(phi, theta, *w)      # *w unpacks w into p, q, r
        R_plus = rotation_matrix(*(eta + h * eta_dot))
        R_minus = rotation_matrix(*(eta - h * eta_dot))
        dR_dt = (R_plus - R_minus) / (2 * h)
        np.testing.assert_allclose(dR_dt, rotation_matrix(*eta) @ skew(w), atol=1e-6)


def test_rates_blow_up_near_gimbal_lock():
    # Near theta = 90 deg, a small body yaw rate needs huge Euler-angle rates.
    rates = euler_rates(0.0, 89.9 * DEG, 0.0, 0.0, 1.0)
    assert np.max(np.abs(rates)) > 100


# --- Step 1c: equations of motion ----------------------------------------------------------

import pytest  # noqa: E402

from quadsim.dynamics import state_derivative  # noqa: E402
from quadsim.params import load_vehicle, without_drag  # noqa: E402


@pytest.fixture
def params():
    # A pytest "fixture": any test with an argument called `params` gets this value.
    return load_vehicle()


def hover_state():
    x = np.zeros(12)
    x[2] = 1.0   # 1 m up, level, at rest
    return x


def test_state_derivative_shape(params):
    xdot = state_derivative(0.0, hover_state(), np.zeros(4), params)
    assert np.shape(xdot) == (12,)


def test_hover_is_an_equilibrium(params):
    # Thrust equal to weight, no torque, level and at rest: nothing changes.
    u = np.array([params.mass * params.gravity, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(state_derivative(0.0, hover_state(), u, params),
                               np.zeros(12), atol=1e-12)


def test_free_fall(params):
    # No thrust and no drag: acceleration is exactly (0, 0, -g), and position changes at
    # the velocity. (Drag has its own tests in tests/test_drag.py.)
    params = without_drag(params)
    x = hover_state()
    x[3:6] = [1.0, -2.0, 0.5]
    xdot = state_derivative(0.0, x, np.zeros(4), params)
    np.testing.assert_allclose(xdot[0:3], [1.0, -2.0, 0.5], atol=1e-12)
    np.testing.assert_allclose(xdot[3:6], [0.0, 0.0, -params.gravity], atol=1e-12)
    np.testing.assert_allclose(xdot[6:12], np.zeros(6), atol=1e-12)


def test_tilted_thrust_accelerates_sideways(params):
    # Rolled 30 deg with thrust = weight: thrust tips towards -y (the right), so
    # a_y = -g sin 30 = -4.905 m/s^2 and a_z = g (cos 30 - 1) = -1.314 m/s^2 (it sinks).
    x = hover_state()
    x[6] = 30 * DEG
    u = np.array([params.mass * params.gravity, 0.0, 0.0, 0.0])
    xdot = state_derivative(0.0, x, u, params)
    np.testing.assert_allclose(xdot[3:6], [0.0, -4.905, -1.3142907888746564], atol=1e-9)


def test_single_axis_torque(params):
    # At rest, a torque about one axis gives angular acceleration torque / inertia.
    tau = 1e-5
    for axis in range(3):
        u = np.zeros(4)
        u[1 + axis] = tau
        xdot = state_derivative(0.0, hover_state(), u, params)
        expected = np.zeros(3)
        expected[axis] = tau / params.inertia[axis, axis]
        np.testing.assert_allclose(xdot[9:12], expected, rtol=1e-12, atol=1e-12)


def test_gyroscopic_term_hand_values(params):
    # Torque-free, spinning about two axes at once. Expected values worked out by hand from
    # Euler's equations with Ixx, Iyy, Izz from vehicle.yaml (not from the code under test).
    x = hover_state()
    x[9:12] = [0.0, 2.0, 3.0]                       # q = 2, r = 3 rad/s
    xdot = state_derivative(0.0, x, np.zeros(4), params)
    assert xdot[9] == pytest.approx(-4.564181970357918, rel=1e-9)   # p_dot
    assert xdot[10] == pytest.approx(0.0, abs=1e-12)
    assert xdot[11] == pytest.approx(0.0, abs=1e-12)

    x[9:12] = [1.0, 0.0, 3.0]                       # p = 1, r = 3 rad/s
    xdot = state_derivative(0.0, x, np.zeros(4), params)
    assert xdot[10] == pytest.approx(2.2857069951599467, rel=1e-9)  # q_dot


def test_torque_free_rotation_keeps_kinetic_energy(params):
    # With no torque, rotational kinetic energy 0.5 w.I.w is constant, so its rate
    # w . (I @ w_dot) must be zero, for any spin.
    rng = np.random.default_rng(seed=2)
    for _ in range(20):
        x = hover_state()
        x[6:9] = rng.uniform(-0.5, 0.5, size=3)
        w = rng.uniform(-5.0, 5.0, size=3)
        x[9:12] = w
        w_dot = state_derivative(0.0, x, np.zeros(4), params)[9:12]
        assert np.dot(w, params.inertia @ w_dot) == pytest.approx(0.0, abs=1e-15)


def test_angle_rates_use_euler_rates(params):
    x = hover_state()
    x[6:9] = [0.2, -0.3, 1.0]
    x[9:12] = [0.5, -1.0, 2.0]
    xdot = state_derivative(0.0, x, np.zeros(4), params)
    np.testing.assert_allclose(xdot[6:9], euler_rates(0.2, -0.3, 0.5, -1.0, 2.0), atol=1e-12)
