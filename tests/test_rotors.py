"""Step 2 tests: rotors and mixer. (2a: the mixer. More are added for each part of step 2.)"""

import numpy as np
import pytest

from quadsim.params import load_vehicle
from quadsim.rotors import inverse_mixer, mixer, mixer_matrix


@pytest.fixture
def params():
    return load_vehicle()


def one_rotor(i, w):
    """Rotor speeds with only rotor i (1-4) spinning, at w rad/s."""
    omega = np.zeros(4)
    omega[i - 1] = w
    return omega


# --- Step 2a: mixer ----------------------------------------------------------------------

def test_mixer_matrix_shape_and_invertible(params):
    M = mixer_matrix(params)
    assert M.shape == (4, 4)
    assert abs(np.linalg.det(M)) > 0   # must be invertible, or the inverse mixer is impossible


def test_mixer_output_shape(params):
    assert np.shape(mixer(np.full(4, 1000.0), params)) == (4,)


def test_equal_speeds_give_thrust_and_no_torque(params):
    w = 1900.0
    u = mixer(np.full(4, w), params)
    assert u[0] == pytest.approx(4 * params.k_thrust * w**2, rel=1e-12)
    np.testing.assert_allclose(u[1:], np.zeros(3), atol=1e-15)


def test_hover_speed_holds_the_weight(params):
    # Cross-check with step 0: at omega_hover = 1900.8 rad/s (from the published fits) the
    # four rotors carry the weight. Not exact (k_T was rounded to 5 figures), so 0.1 %.
    u = mixer(np.full(4, 1900.8), params)
    assert u[0] == pytest.approx(params.mass * params.gravity, rel=1e-3)


def test_single_rotor_1_front_right_ccw(params):
    # Rotor 1 alone, at (+d, -d), spinning CCW: lifts the front-right corner.
    w = 2000.0
    T1 = params.k_thrust * w**2
    d = params.moment_arm_xy
    u = mixer(one_rotor(1, w), params)
    assert u[0] == pytest.approx(T1, rel=1e-12)
    assert u[1] == pytest.approx(-d * T1, rel=1e-12)    # right side up: roll LEFT (tau_x < 0)
    assert u[2] == pytest.approx(-d * T1, rel=1e-12)    # front up: NOSE UP (tau_y < 0)
    assert u[3] == pytest.approx(-params.k_torque * w**2, rel=1e-12)   # CCW rotor: body pushed CW


def test_left_rotors_roll_right(params):
    # Speed up the left pair (3, 4): left side rises, right side drops = positive roll.
    u = mixer(np.array([1900.0, 1900.0, 2000.0, 2000.0]), params)
    assert u[1] > 0
    assert u[2] == pytest.approx(0.0, abs=1e-15)
    assert u[3] == pytest.approx(0.0, abs=1e-15)


def test_rear_rotors_pitch_nose_down(params):
    # Speed up the rear pair (2, 3): tail rises = nose down = positive pitch (our convention).
    u = mixer(np.array([1900.0, 2000.0, 2000.0, 1900.0]), params)
    assert u[2] > 0
    assert u[1] == pytest.approx(0.0, abs=1e-15)
    assert u[3] == pytest.approx(0.0, abs=1e-15)


def test_cw_rotors_yaw_left(params):
    # Speed up the CW pair (2, 4): their drag torque pushes the body CCW = positive yaw.
    u = mixer(np.array([1900.0, 2000.0, 1900.0, 2000.0]), params)
    assert u[3] > 0
    assert u[1] == pytest.approx(0.0, abs=1e-15)
    assert u[2] == pytest.approx(0.0, abs=1e-15)


def test_mixer_is_matrix_times_omega_squared(params):
    rng = np.random.default_rng(seed=3)
    omega = rng.uniform(500.0, 3000.0, size=4)
    np.testing.assert_allclose(mixer(omega, params), mixer_matrix(params) @ omega**2, rtol=1e-12)


# --- Step 2b: inverse mixer and saturation --------------------------------------------------

def test_inverse_mixer_output_shape(params):
    u = np.array([params.mass * params.gravity, 0.0, 0.0, 0.0])
    assert np.shape(inverse_mixer(u, params)) == (4,)


def test_inverse_mixer_hover(params):
    # Thrust = weight, no torque: all four rotors at sqrt(m g / (4 k_T)) = 1900.86 rad/s.
    u = np.array([params.mass * params.gravity, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(inverse_mixer(u, params), np.full(4, 1900.8576139491058),
                               rtol=1e-10)


def test_round_trip_within_limits(params):
    # For speeds the motors can reach: speeds -> mixer -> inverse_mixer gives the same speeds,
    # and inverse_mixer -> mixer gives back the same u. (Mixer round-trip.)
    rng = np.random.default_rng(seed=4)
    for _ in range(50):
        omega = rng.uniform(300.0, 3000.0, size=4)
        u = mixer(omega, params)
        np.testing.assert_allclose(inverse_mixer(u, params), omega, rtol=1e-10)
        np.testing.assert_allclose(mixer(inverse_mixer(u, params), params), u, rtol=1e-10)


def test_always_within_limits_and_never_nan(params):
    # Wild demands (negative thrust, huge torques): output is always a valid speed.
    rng = np.random.default_rng(seed=5)
    for _ in range(200):
        u = np.array([rng.uniform(-1.0, 2.0),
                      *rng.uniform(-0.02, 0.02, size=2),
                      rng.uniform(-0.002, 0.002)])
        omega = inverse_mixer(u, params)
        assert not np.any(np.isnan(omega))
        assert np.all(omega >= params.omega_min) and np.all(omega <= params.omega_max)


def test_too_much_thrust_saturates_at_max(params):
    u = np.array([10.0, 0.0, 0.0, 0.0])   # about 36 x the weight
    np.testing.assert_allclose(inverse_mixer(u, params), np.full(4, params.omega_max))


def test_too_much_yaw_torque_at_low_thrust_is_clipped(params):
    # T = 0.05 N with tau_z = 4e-4 N m needs omega^2 < 0 on the CCW rotors (1 and 3): impossible.
    # They are clipped to 0; the CW rotors (2 and 4) still spin; less yaw torque is delivered.
    u = np.array([0.05, 0.0, 0.0, 4e-4])
    omega = inverse_mixer(u, params)
    assert omega[0] == 0.0 and omega[2] == 0.0
    assert omega[1] == pytest.approx(omega[3]) and omega[1] > 0
    assert mixer(omega, params)[3] < 4e-4
