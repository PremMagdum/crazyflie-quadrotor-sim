"""Step 3a tests: the main loop, controller timing and the zero-order hold."""

import numpy as np
import pytest

from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.sim import simulate
from tools.step2_checks import simulate_plant


@pytest.fixture
def params():
    return load_vehicle()


class SpyController:
    """A test controller that records every call and returns a command that changes with t,
    so we can see exactly when the loop called it and what it was given."""

    def __init__(self, omega_base):
        self.omega_base = omega_base
        self.call_times = []
        self.call_states = []

    def __call__(self, t, x):
        self.call_times.append(t)
        self.call_states.append(np.array(x, copy=True))
        return self.command_at(t)

    def command_at(self, t):
        # a different command at every control instant: base + 10 rad/s per ms
        return self.omega_base + 10_000.0 * t * np.ones(4)


# --- shapes and the time grid ------------------------------------------------------------

def test_output_shapes(params):
    x0, w = hover_trim(params)
    times, states, commands = simulate(x0, lambda t, x: w, params, t_end=0.01)
    assert times.shape == (11,)
    assert states.shape == (11, 16)
    assert commands.shape == (10, 4)


def test_time_grid(params):
    x0, w = hover_trim(params)
    times, states, _ = simulate(x0, lambda t, x: w, params, t_end=0.5)
    assert times[0] == 0.0
    assert times[-1] == pytest.approx(0.5, abs=1e-12)
    np.testing.assert_allclose(np.diff(times), 1e-3, atol=1e-12)
    np.testing.assert_array_equal(states[0], x0)


def test_x0_not_changed(params):
    x0, w = hover_trim(params)
    x0_before = x0.copy()
    simulate(x0, lambda t, x: w * 1.1, params, t_end=0.05)  # 10 % fast: the state moves
    np.testing.assert_array_equal(x0, x0_before)


def test_rejects_control_step_not_a_multiple_of_physics_step(params):
    x0, w = hover_trim(params)
    with pytest.raises(ValueError):
        simulate(x0, lambda t, x: w, params, t_end=0.01, dt_control=0.0015)


# --- controller timing -------------------------------------------------------------------

def test_controller_called_once_per_control_step(params):
    # 1 s at 500 Hz: exactly 500 calls, at t = 0, 0.002, ..., 0.998.
    # (A long run on purpose: a timing rule based on float comparisons drifts and misses calls.)
    x0, w = hover_trim(params)
    spy = SpyController(w)
    simulate(x0, spy, params, t_end=1.0)
    assert len(spy.call_times) == 500
    np.testing.assert_allclose(spy.call_times, 0.002 * np.arange(500), atol=1e-12)


def test_controller_sees_the_state_at_its_call_time(params):
    x0, w = hover_trim(params)
    spy = SpyController(w)
    _, states, _ = simulate(x0, spy, params, t_end=0.02)
    for k, x_seen in enumerate(spy.call_states):
        np.testing.assert_array_equal(x_seen, states[2 * k])


def test_control_rate_equal_to_physics_rate(params):
    x0, w = hover_trim(params)
    spy = SpyController(w)
    simulate(x0, spy, params, t_end=0.01, dt_control=0.001)
    assert len(spy.call_times) == 10


# --- zero-order hold ---------------------------------------------------------------------

def test_command_is_held_between_control_instants(params):
    # Controller at 500 Hz, physics at 1 kHz: each command is applied for 2 physics steps,
    # and it is exactly what the controller returned at the start of those 2 steps.
    x0, w = hover_trim(params)
    spy = SpyController(w)
    times, _, commands = simulate(x0, spy, params, t_end=0.02)
    for i in range(len(commands)):
        t_last_call = 0.002 * (i // 2)
        np.testing.assert_allclose(commands[i], spy.command_at(t_last_call), atol=1e-9)


def test_constant_controller_matches_open_loop_rk4(params):
    # With a constant command, the closed loop must give exactly the step-2 open-loop result:
    # the loop adds timing, nothing else.
    x0, w = hover_trim(params)
    x0[6] = np.deg2rad(1.0)  # 1 degree of roll so the run is not trivial
    _, states, _ = simulate(x0, lambda t, x: w, params, t_end=1.0)
    _, states_ref = simulate_plant(x0, w, 1.0, params)
    np.testing.assert_allclose(states, states_ref, rtol=0, atol=1e-12)
