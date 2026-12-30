"""Step 4e tests: AltitudeModeController (altitude + attitude -> rate loop -> inverse mixer)."""

import math

import numpy as np
import pytest

from quadsim.controllers.cascade import (AltitudeLoop, AltitudeModeController,
                                         AttitudeLoop, RateLoop)
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.rotors import mixer
from quadsim.sim import simulate

PARAMS = load_vehicle()
DT = 0.002
M, G = PARAMS.mass, PARAMS.gravity
W = M * G
# Test values only, not tuning choices. Rate and attitude: the decided step 4c/4d gains.
RATE = {"p": (8.747e-4, 0, 2.629e-5), "q": (8.791e-4, 0, 2.642e-5), "r": (1.545e-3, 0, 4.642e-5)}
ATT = {"phi": (5.0, 0, 0), "theta": (5.0, 0, 0), "psi": (6.0, 0, 0)}


def make(setpoint_fn, z_gains=(1.0, 0.0, 2.0), accel_max=math.inf):
    alt = AltitudeLoop(z_gains, DT, PARAMS, accel_max)
    att = AttitudeLoop(ATT, DT, (2.0, 2.0, 1.0))
    rate = RateLoop(RATE, DT)
    return AltitudeModeController(alt, att, rate, PARAMS, setpoint_fn)


def hold(z_des, attitude=(0.0, 0.0, 0.0)):
    return lambda t: (z_des, np.array(attitude))


def test_hover_at_setpoint_gives_trim():
    x, omega_trim = hover_trim(PARAMS, (0.0, 0.0, 1.0))
    omega = make(hold(1.0))(0.0, x)
    assert omega.shape == (4,)
    assert omega == pytest.approx(omega_trim, rel=1e-12)


def test_height_error_raises_total_thrust():
    # 0.5 m below the setpoint, kp = 1 /s^2: T = m (g + 0.5)
    x, _ = hover_trim(PARAMS, (0.0, 0.0, 1.0))
    omega = make(hold(1.5))(0.0, x)
    assert mixer(omega, PARAMS)[0] == pytest.approx(M * (G + 0.5), rel=1e-9)
    assert np.ptp(omega) == pytest.approx(0.0, abs=1e-9)     # level: all rotors equal


def test_measured_tilt_is_compensated():
    # rolled 0.1 rad, at the height setpoint: thrust is m g / cos(0.1), not m g
    x, _ = hover_trim(PARAMS, (0.0, 0.0, 1.0))
    x[6] = 0.1
    omega = make(hold(1.0))(0.0, x)
    assert mixer(omega, PARAMS)[0] == pytest.approx(W / math.cos(0.1), rel=1e-9)
    # and the attitude loop is working: negative roll torque to level the vehicle
    assert mixer(omega, PARAMS)[1] < 0


def test_state_not_changed():
    x, _ = hover_trim(PARAMS, (0.0, 0.0, 1.0))
    x[6] = 0.1
    x_copy = x.copy()
    make(hold(1.3))(0.0, x)
    assert np.array_equal(x, x_copy)


def test_closed_loop_climbs_to_setpoint():
    # slow, well-damped test gains (kp 1, kd 2: zeta = 1, wn = 1 rad/s), 1 m climb
    x0, _ = hover_trim(PARAMS, (0.0, 0.0, 1.0))
    times, states, _ = simulate(x0, make(hold(2.0)), PARAMS, 10.0)
    z = states[:, 2]
    assert z[-1] == pytest.approx(2.0, abs=0.01)
    assert z.max() < 2.0 + 0.01                               # critically damped: ~no overshoot
    assert np.max(np.abs(states[:, 6:8])) < 1e-6             # stays level
    assert np.max(np.abs(states[:, 0:2])) < 1e-6             # so no sideways drift


def test_tilted_hold_keeps_height():
    # roll setpoint 10 deg, height setpoint = start: tilt compensation stops the sink.
    # (with thrust held at m g the vehicle would sink about 0.15 m/s^2 * t^2 / 2)
    x0, _ = hover_trim(PARAMS, (0.0, 0.0, 1.0))
    ctrl = make(hold(1.0, (math.radians(10.0), 0.0, 0.0)), z_gains=(4.0, 0.0, 4.0))
    times, states, _ = simulate(x0, ctrl, PARAMS, 3.0)
    assert np.max(np.abs(states[:, 2] - 1.0)) < 0.01
