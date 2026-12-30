"""Step 5b tests: aerodynamic drag on the velocity RELATIVE TO THE AIR (wind enters here).

Model (config/vehicle.yaml, linear_drag): in the body frame, F_drag_B = -c * v_rel_B with
c = [cx, cy, cz] applied per axis, where v_rel = v - wind is the vehicle's velocity relative to
the air, written in the body frame. The force is then turned back into the inertial frame.
"""

import math
from dataclasses import replace

import numpy as np
import pytest

from quadsim.dynamics import rotation_matrix, state_derivative
from quadsim.integrator import rk4_step
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim, plant_derivative

PARAMS = load_vehicle()
M = PARAMS.mass
CX, CY, CZ = PARAMS.linear_drag
HOVER_U = np.array([M * PARAMS.gravity, 0.0, 0.0, 0.0])     # thrust = weight, no torque


def level_state(v=(0.0, 0.0, 0.0), angles=(0.0, 0.0, 0.0)):
    x = np.zeros(12)
    x[2] = 1.0
    x[3:6] = v
    x[6:9] = angles
    return x


def accel(x, wind=None, params=PARAMS, u=HOVER_U):
    if wind is None:
        return state_derivative(0.0, x, u, params)[3:6]
    return state_derivative(0.0, x, u, params, wind=np.array(wind, dtype=float))[3:6]


def test_at_rest_in_still_air_no_drag():
    assert accel(level_state()) == pytest.approx([0.0, 0.0, 0.0], abs=1e-12)


def test_wind_defaults_to_still_air():
    x = level_state(v=(0.3, -0.2, 0.1), angles=(0.1, -0.05, 0.4))
    assert accel(x) == pytest.approx(accel(x, wind=[0.0, 0.0, 0.0]), abs=1e-15)


def test_moving_forward_is_slowed():
    # level, 1 m/s along +x, still air: a_x = -cx * 1 / m = -0.249 m/s^2
    assert accel(level_state(v=(1.0, 0.0, 0.0))) == pytest.approx([-CX / M, 0.0, 0.0], rel=1e-12)


def test_climbing_uses_cz():
    a = accel(level_state(v=(0.0, 0.0, 1.0)))
    assert a == pytest.approx([0.0, 0.0, -CZ / M], rel=1e-12, abs=1e-15)


def test_wind_pushes_a_vehicle_at_rest():
    # 2 m/s wind along +x, vehicle still: the air moves at -2 m/s relative to the vehicle...
    # so the drag pushes it along +x: a_x = +cx * 2 / m = +0.4985 m/s^2 (results.md A0: ~0.014 N)
    a = accel(level_state(), wind=[2.0, 0.0, 0.0])
    assert a == pytest.approx([2.0 * CX / M, 0.0, 0.0], rel=1e-12, abs=1e-15)
    assert M * a[0] == pytest.approx(0.01396, rel=1e-3)


def test_moving_with_the_wind_feels_no_drag():
    x = level_state(v=(1.5, -0.5, 0.0))
    assert accel(x, wind=[1.5, -0.5, 0.0]) == pytest.approx([0.0, 0.0, 0.0], abs=1e-12)


def test_drag_is_applied_in_the_body_frame():
    # different coefficient on each body axis, so a frame mix-up shows. Yaw 90 deg: body y
    # points along inertial -x, so moving along inertial +x is moving along body -y and
    # feels cy, not cx.
    params = replace(PARAMS, linear_drag=np.array([1e-3, 4e-3, 9e-3]))
    a = accel(level_state(v=(1.0, 0.0, 0.0), angles=(0.0, 0.0, math.pi / 2)), params=params)
    assert a == pytest.approx([-4e-3 / M, 0.0, 0.0], rel=1e-9, abs=1e-12)


def test_tilted_body_frame_general_case():
    # any attitude: drag must equal R (-c * (R^T v_rel)) / m
    params = replace(PARAMS, linear_drag=np.array([1e-3, 4e-3, 9e-3]))
    angles = (0.3, -0.2, 1.1)
    v, wind = np.array([0.7, -0.4, 0.2]), np.array([-0.5, 1.0, 0.0])
    R = rotation_matrix(*angles)
    drag = R @ (-params.linear_drag * (R.T @ (v - wind))) / M
    no_drag = accel(level_state(v=v, angles=angles), wind=wind,
                    params=replace(params, linear_drag=np.zeros(3)))
    got = accel(level_state(v=v, angles=angles), wind=wind, params=params)
    assert got - no_drag == pytest.approx(drag, rel=1e-9, abs=1e-15)


def test_drag_does_not_touch_rotation():
    x = level_state(v=(1.0, 2.0, -0.5), angles=(0.2, 0.1, 0.3))
    x[9:12] = [0.3, -0.2, 0.1]
    with_wind = state_derivative(0.0, x, HOVER_U, PARAMS, wind=np.array([3.0, 0.0, 0.0]))
    still = state_derivative(0.0, x, HOVER_U, PARAMS)
    assert with_wind[[0, 1, 2, 6, 7, 8, 9, 10, 11]] == pytest.approx(
        still[[0, 1, 2, 6, 7, 8, 9, 10, 11]], abs=1e-15)


def test_glide_decays_with_time_constant_m_over_c():
    # level, thrust = weight, moving at 1 m/s along +x: vx(t) = exp(-cx t / m) (tau = m/cx = 4.0 s)
    x = level_state(v=(1.0, 0.0, 0.0))
    dt = 0.001
    f = lambda t, s, u, p: state_derivative(t, s, u, p)
    for k in range(2000):
        x = rk4_step(f, k * dt, x, HOVER_U, dt, PARAMS)
    assert x[3] == pytest.approx(math.exp(-CX * 2.0 / M), rel=1e-9)


def test_plant_passes_the_wind_through():
    x, _ = hover_trim(PARAMS)
    omega = x[12:]
    xd = plant_derivative(0.0, x, omega, PARAMS, wind=np.array([2.0, 0.0, 0.0]))
    assert xd[3] == pytest.approx(2.0 * CX / M, rel=1e-9)
    assert plant_derivative(0.0, x, omega, PARAMS)[3] == pytest.approx(0.0, abs=1e-12)
