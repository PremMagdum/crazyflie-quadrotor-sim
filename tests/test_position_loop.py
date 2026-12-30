"""Step 4f tests: PositionLoop (x, y errors -> horizontal accelerations -> roll, pitch setpoints)."""

import math

import numpy as np
import pytest

from quadsim.controllers.cascade import PositionLoop
from quadsim.dynamics import rotation_matrix
from quadsim.params import load_vehicle

PARAMS = load_vehicle()
DT = 0.002
G = PARAMS.gravity


def make(kp=2.0, ki=0.0, kd=0.0, **kwargs):
    """Test gains only, not a tuning choice."""
    return PositionLoop({"x": (kp, ki, kd), "y": (kp, ki, kd)}, DT, PARAMS, **kwargs)


def thrust_direction_accel(angles, psi):
    """Horizontal acceleration [m/s^2] that a thrust of m g along body z gives at these angles."""
    phi, theta = angles
    return G * rotation_matrix(phi, theta, psi)[0:2, 2]


def test_at_setpoint_gives_level():
    angles = make().update(np.array([1.0, -2.0]), np.array([1.0, -2.0]), 0.3)
    assert isinstance(angles, np.ndarray)
    assert angles.shape == (2,)
    assert np.allclose(angles, 0.0, atol=1e-15)


def test_forward_error_at_zero_yaw_pitches_nose_down():
    # x error 0.5 m, kp 2 -> a_x = 1 m/s^2 -> pitch theta = a_x / g, no roll
    phi, theta = make().update(np.array([0.5, 0.0]), np.zeros(2), 0.0)
    assert theta == pytest.approx(1.0 / G, rel=1e-12)
    assert phi == pytest.approx(0.0, abs=1e-15)


def test_left_error_at_zero_yaw_rolls_left_side_down():
    # +y is LEFT. Positive roll puts the right side down and pushes toward -y,
    # so moving to +y needs NEGATIVE roll: phi = -a_y / g
    phi, theta = make().update(np.array([0.0, 0.5]), np.zeros(2), 0.0)
    assert phi == pytest.approx(-1.0 / G, rel=1e-12)
    assert theta == pytest.approx(0.0, abs=1e-15)


def test_yaw_90_deg_turns_an_x_error_into_roll():
    # nose points along +y. Then inertial +x is on the vehicle's RIGHT: right side down,
    # positive roll, and no pitch
    phi, theta = make().update(np.array([0.5, 0.0]), np.zeros(2), math.pi / 2)
    assert phi == pytest.approx(1.0 / G, rel=1e-12)
    assert theta == pytest.approx(0.0, abs=1e-12)


@pytest.mark.parametrize("psi", [0.0, 0.5, -1.2, 2.8, 4.0])
@pytest.mark.parametrize("err", [(0.25, 0.0), (0.0, -0.25), (0.2, 0.15), (-0.1, 0.2)])
def test_thrust_points_where_asked_at_any_yaw(psi, err):
    # whatever the yaw, the tilted thrust must give (a_x, a_y) = kp * error
    # (to small-angle accuracy: angles here are about 0.05 rad)
    err = np.array(err)
    angles = make(kp=2.0).update(err, np.zeros(2), psi)
    assert thrust_direction_accel(angles, psi) == pytest.approx(2.0 * err, rel=1e-2, abs=1e-3)


def test_acceleration_limit_per_axis():
    # x error 10 m would ask 20 m/s^2: clipped to 2 m/s^2 -> theta = 2 / g
    phi, theta = make(accel_max=2.0).update(np.array([10.0, 0.0]), np.zeros(2), 0.0)
    assert theta == pytest.approx(2.0 / G, rel=1e-12)


def test_tilt_limit():
    tilt_max = math.radians(20.0)
    phi, theta = make(kp=100.0, tilt_max=tilt_max).update(np.array([5.0, -5.0]), np.zeros(2), 0.0)
    assert theta == pytest.approx(tilt_max, rel=1e-12)
    assert phi == pytest.approx(tilt_max, rel=1e-12)
    phi, theta = make(kp=100.0, tilt_max=tilt_max).update(np.array([-5.0, 5.0]), np.zeros(2), 0.0)
    assert theta == pytest.approx(-tilt_max, rel=1e-12)
    assert phi == pytest.approx(-tilt_max, rel=1e-12)


def test_derivative_on_measurement_brakes():
    # moving +x at 1 m/s at the setpoint: D part = -kd * 1 m/s -> pitch back (negative)
    loop = make(kp=0.0, kd=0.5)
    loop.update(np.array([0.0, 0.0]), np.array([0.0, 0.0]), 0.0)
    phi, theta = loop.update(np.array([DT, 0.0]), np.array([DT, 0.0]), 0.0)
    assert theta == pytest.approx(-0.5 / G, rel=1e-9)


def test_reset():
    loop = make(kp=0.0, ki=1.0, kd=1.0)
    for i in range(20):
        loop.update(np.array([1.0, 1.0]), np.array([0.01 * i, 0.0]), 0.0)
    loop.reset()
    assert np.allclose(loop.update(np.zeros(2), np.zeros(2), 0.0), 0.0, atol=1e-15)


def test_inputs_not_changed():
    sp, xy = np.array([1.0, 2.0]), np.array([0.5, -0.5])
    make().update(sp, xy, 0.7)
    assert np.array_equal(sp, [1.0, 2.0])
    assert np.array_equal(xy, [0.5, -0.5])
