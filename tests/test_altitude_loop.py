"""Step 4e tests: AltitudeLoop (height error -> vertical acceleration -> tilt-compensated thrust)."""

import math

import numpy as np
import pytest

from quadsim.controllers.cascade import AltitudeLoop
from quadsim.params import load_vehicle

PARAMS = load_vehicle()
DT = 0.002
M, G = PARAMS.mass, PARAMS.gravity
W = M * G                                              # hover thrust m g [N]
T_MAX = 4 * PARAMS.k_thrust * PARAMS.omega_max ** 2    # [N]


def make(kp=2.0, ki=0.0, kd=0.0, **kwargs):
    """Test gains only, not a tuning choice."""
    return AltitudeLoop((kp, ki, kd), DT, PARAMS, **kwargs)


def test_at_setpoint_and_level_gives_weight():
    T = make().update(1.0, 1.0, 0.0, 0.0)
    assert isinstance(T, float)
    assert T == pytest.approx(W, rel=1e-12)


def test_p_term_adds_mass_times_acceleration():
    # error 0.5 m, kp 2 /s^2 -> a_z_des = 1 m/s^2 -> T = m (g + 1)
    T = make(kp=2.0).update(2.0, 1.5, 0.0, 0.0)
    assert T == pytest.approx(M * (G + 1.0), rel=1e-12)


def test_negative_error_reduces_thrust():
    T = make(kp=2.0).update(1.0, 1.5, 0.0, 0.0)
    assert T == pytest.approx(M * (G - 1.0), rel=1e-12)


def test_tilt_compensation_at_setpoint():
    phi, theta = 0.2, -0.1
    T = make().update(1.0, 1.0, phi, theta)
    assert T == pytest.approx(W / (math.cos(phi) * math.cos(theta)), rel=1e-12)
    # and its vertical part is exactly the weight
    assert T * math.cos(phi) * math.cos(theta) == pytest.approx(W, rel=1e-12)


def test_tilt_compensation_divides_the_whole_demand():
    # a_z_des = 1 m/s^2 while rolled 10 deg: T = m (g + 1) / cos(10 deg)
    phi = math.radians(10.0)
    T = make(kp=2.0).update(2.0, 1.5, phi, 0.0)
    assert T == pytest.approx(M * (G + 1.0) / math.cos(phi), rel=1e-12)


def test_cos_floor_at_large_tilt():
    phi = math.radians(80.0)           # cos(phi) = 0.17 < cos_min = 0.5
    T = make(cos_min=0.5).update(1.0, 1.0, phi, 0.0)
    assert T == pytest.approx(W / 0.5, rel=1e-12)


def test_cos_floor_past_ninety_degrees_keeps_thrust_positive():
    T = make().update(1.0, 1.0, math.radians(120.0), 0.0)   # upside-down-ish: cos < 0
    assert T == pytest.approx(W / 0.5, rel=1e-12)


def test_acceleration_limit():
    # error 10 m with kp 2 would ask for 20 m/s^2; clipped to 3 m/s^2
    T = make(kp=2.0, accel_max=3.0).update(11.0, 1.0, 0.0, 0.0)
    assert T == pytest.approx(M * (G + 3.0), rel=1e-12)
    T = make(kp=2.0, accel_max=3.0).update(-9.0, 1.0, 0.0, 0.0)
    assert T == pytest.approx(M * (G - 3.0), rel=1e-12)


def test_thrust_clipped_to_zero_and_max():
    loop = make(kp=100.0)              # no accel limit
    T = loop.update(0.0, 1.0, 0.0, 0.0)                    # asks for -100 m/s^2
    assert T == 0.0
    assert isinstance(T, float)                            # a float, not the int 0
    loop = make(kp=100.0)
    assert loop.update(2.0, 1.0, 0.0, 0.0) == pytest.approx(T_MAX, rel=1e-12)


def test_derivative_on_measurement_damps_climb():
    # z rises 1 m/s at the setpoint: D part = -kd * 1 m/s on the 2nd call
    loop = make(kp=0.0, kd=1.5)
    loop.update(1.0, 1.0, 0.0, 0.0)
    T = loop.update(1.0 + DT, 1.0 + DT, 0.0, 0.0)
    assert T == pytest.approx(M * (G - 1.5), rel=1e-9)


def test_integral_builds_up():
    # constant error 0.1 m, ki 1 /s^3: after n calls the I part is ki * 0.1 * n * DT
    loop = make(kp=0.0, ki=1.0)
    n = 50
    for _ in range(n):
        T = loop.update(1.1, 1.0, 0.0, 0.0)
    assert T == pytest.approx(M * (G + 0.1 * n * DT), rel=1e-9)


def test_reset_forgets_integral_and_previous_height():
    loop = make(kp=0.0, ki=1.0, kd=1.0)
    for i in range(20):
        loop.update(1.1, 1.0 + 0.01 * i, 0.0, 0.0)
    loop.reset()
    assert loop.update(1.0, 1.0, 0.0, 0.0) == pytest.approx(W, rel=1e-12)


def test_inputs_not_changed():
    angles = np.array([0.1, 0.2])
    make().update(1.0, 0.5, angles[0], angles[1])
    assert np.array_equal(angles, [0.1, 0.2])
