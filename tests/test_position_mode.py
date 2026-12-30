"""Step 4f tests: PositionModeController (the full cascade)."""

import math

import numpy as np
import pytest

from quadsim.controllers.cascade import (AltitudeLoop, AttitudeLoop, PositionLoop,
                                         PositionModeController, RateLoop)
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.rotors import mixer
from quadsim.sim import simulate

PARAMS = load_vehicle()
DT = 0.002
# Test values only. Rate, attitude, altitude: the decided step 4c-4e gains.
RATE = {"p": (8.747e-4, 0, 2.629e-5), "q": (8.791e-4, 0, 2.642e-5), "r": (1.545e-3, 0, 4.642e-5)}
ATT = {"phi": (5.0, 0, 0), "theta": (5.0, 0, 0), "psi": (6.0, 0, 0)}
ALT = (9.0, 0.0, 4.8)
POS = {"x": (0.5, 0.0, 1.2), "y": (0.5, 0.0, 1.2)}      # slow, well damped: test value only


def make(setpoint_fn):
    pos = PositionLoop(POS, DT, PARAMS, accel_max=3.0, tilt_max=math.radians(20.0))
    alt = AltitudeLoop(ALT, DT, PARAMS, 5.0)
    att = AttitudeLoop(ATT, DT, (2.0, 2.0, 1.0))
    rate = RateLoop(RATE, DT)
    return PositionModeController(pos, alt, att, rate, PARAMS, setpoint_fn)


def hold(position, yaw=0.0):
    return lambda t: (np.array(position, dtype=float), yaw)


def hover_state(yaw=0.0):
    x, omega_trim = hover_trim(PARAMS, (0.0, 0.0, 1.0))
    x[8] = yaw
    return x, omega_trim


def test_hover_at_setpoint_gives_trim():
    x, omega_trim = hover_state()
    omega = make(hold((0.0, 0.0, 1.0)))(0.0, x)
    assert omega.shape == (4,)
    assert omega == pytest.approx(omega_trim, rel=1e-12)


def test_forward_error_asks_for_nose_down_pitch_torque():
    x, _ = hover_state()
    u = mixer(make(hold((1.0, 0.0, 1.0)))(0.0, x), PARAMS)
    assert u[2] > 0                                   # tau_y > 0: pitch up = nose down
    assert u[1] == pytest.approx(0.0, abs=1e-12)      # no roll torque
    assert u[0] == pytest.approx(PARAMS.mass * PARAMS.gravity, rel=1e-9)   # still level: m g


def test_yaw_setpoint_reaches_the_attitude_loop():
    x, _ = hover_state()
    u = mixer(make(hold((0.0, 0.0, 1.0), yaw=0.3))(0.0, x), PARAMS)
    assert u[3] > 0                                   # positive yaw torque


def test_state_not_changed():
    x, _ = hover_state(0.4)
    x_copy = x.copy()
    make(hold((1.0, -1.0, 1.5)))(0.0, x)
    assert np.array_equal(x, x_copy)


def closed_loop(yaw, target, t_end=12.0):
    x0, _ = hover_state(yaw)
    _, states, _ = simulate(x0, make(hold(target, yaw)), PARAMS, t_end)
    return states


def test_closed_loop_flies_to_a_point():
    states = closed_loop(0.0, (1.0, 0.0, 1.0))
    assert states[-1, 0:3] == pytest.approx([1.0, 0.0, 1.0], abs=0.01)
    assert np.max(np.abs(states[:, 1])) < 1e-6        # no sideways wander
    assert np.max(np.abs(states[:, 6:8])) < math.radians(20.0) + 1e-3


def test_closed_loop_flies_to_a_point_while_yawed():
    # nose at 120 deg: a wrong yaw rotation in the mapping sends it the wrong way or spirals
    states = closed_loop(math.radians(120.0), (1.0, -0.5, 1.5))
    assert states[-1, 0:3] == pytest.approx([1.0, -0.5, 1.5], abs=0.01)
    assert states[-1, 8] == pytest.approx(math.radians(120.0), abs=1e-3)
