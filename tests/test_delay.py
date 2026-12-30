"""Step 10 tests: the delay from controller to motors, and the kick_decay rule.

None of these tests runs the PID or the LQR with a delay, so they give away nothing about the
results: the predictions in results.md F0 are fixed before any such run.
"""

import numpy as np
import pytest

from quadsim.metrics import kick_decay
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.sim import simulate
from tools.delay_sweep import critical_delay
from tools.run_scenario import run

PARAMS = load_vehicle()


class Counter:
    """Test controller: its k-th call returns trim + k (rad/s), so every command is labelled
    with the call that made it. Also records what it was given."""

    def __init__(self, base):
        self.base, self.times, self.seen = base, [], []

    def __call__(self, t, x):
        self.times.append(t)
        self.seen.append(np.array(x, copy=True))
        return self.base + len(self.times)


def labelled_run(delay, t_end=0.02, **kwargs):
    x0, w = hover_trim(PARAMS)
    ctrl = Counter(w)
    times, states, commands = simulate(x0, ctrl, PARAMS, t_end, delay=delay, **kwargs)
    # label 0 = still the starting speed; label k = the command from call k
    return ctrl, states, np.round(commands[:, 0] - w[0]).astype(int), commands


# --- the delay ----------------------------------------------------------------------------

def test_zero_delay_changes_nothing():
    x0, w = hover_trim(PARAMS)
    a = simulate(x0, Counter(w), PARAMS, 0.05)
    b = simulate(x0, Counter(w), PARAMS, 0.05, delay=0.0)
    for old, new in zip(a, b):
        np.testing.assert_array_equal(old, new)


@pytest.mark.parametrize("delay_ms", [1, 2, 3, 5, 12])
def test_each_command_arrives_after_the_delay(delay_ms):
    # call k happens at 2(k-1) ms, so at step i (time i ms) the newest command to have
    # arrived is the one from the last control instant at or before (i - delay_ms) ms
    _, _, labels, _ = labelled_run(delay_ms / 1000)
    expected = [0 if i < delay_ms else (i - delay_ms) // 2 + 1 for i in range(20)]
    np.testing.assert_array_equal(labels, expected)


def test_starting_speeds_are_held_until_the_first_command_arrives():
    x0, w = hover_trim(PARAMS)
    x0[12:16] = w + np.array([5.0, -3.0, 2.0, -1.0])
    start = x0[12:16].copy()
    _, _, commands = simulate(x0, Counter(w), PARAMS, 0.01, delay=0.004)
    np.testing.assert_allclose(commands[:4], np.tile(start, (4, 1)), atol=1e-12)
    np.testing.assert_allclose(commands[4], w + 1, atol=1e-12)


def test_controller_timing_and_state_are_not_delayed():
    ctrl, states, _, _ = labelled_run(0.005)
    np.testing.assert_allclose(ctrl.times, 0.002 * np.arange(10), atol=1e-12)
    for k, x_seen in enumerate(ctrl.seen):
        np.testing.assert_array_equal(x_seen, states[2 * k])


def test_the_plant_feels_the_delayed_command():
    # applied command 0 during the first 6 ms, so the rotors cannot change speed before then
    x0, _ = hover_trim(PARAMS)
    _, states, _, _ = labelled_run(0.006)
    np.testing.assert_allclose(states[6, 12:16], x0[12:16], atol=1e-9)
    assert np.all(states[8, 12:16] > x0[12:16] + 1e-3)


def test_delay_longer_than_the_run():
    _, _, labels, _ = labelled_run(0.05)
    np.testing.assert_array_equal(labels, 0)


def test_a_reused_output_array_is_not_overwritten_in_flight():
    # a controller may return the same array object every time, changed in place
    x0, w = hover_trim(PARAMS)
    out = w.copy()

    def reuses(t, x):
        out[:] = w + 1000.0 * t
        return out

    _, _, commands = simulate(x0, reuses, PARAMS, 0.02, delay=0.006)
    np.testing.assert_allclose(commands[10], w + 4.0, atol=1e-9)     # computed at t = 4 ms


@pytest.mark.parametrize("bad", [-0.001, 0.0005, 0.0015])
def test_rejects_bad_delays(bad):
    x0, w = hover_trim(PARAMS)
    with pytest.raises(ValueError):
        simulate(x0, lambda t, x: w, PARAMS, 0.01, delay=bad)


def test_evaluation_scenarios_refuse_a_delay():
    with pytest.raises(PermissionError):
        run("E1", controller="pid", evaluation=True, save=False, delay=0.005)


# --- kick_decay ---------------------------------------------------------------------------

T = np.arange(0, 20.0005, 0.001)
KICK, EARLY, LATE = np.deg2rad(1.0), (2.0, 4.0), (18.0, 20.0)


def wobble(rate, column=6, size=KICK):
    states = np.zeros((len(T), 16))
    states[:, column] = size * np.exp(rate * T) * np.cos(30.0 * T)
    return states


@pytest.mark.parametrize("column", [6, 7, 8])
def test_decaying_is_stable_and_growing_is_not(column):
    assert kick_decay(T, wobble(-0.05, column), KICK, EARLY, LATE)["stable"] is True
    assert kick_decay(T, wobble(+0.05, column), KICK, EARLY, LATE)["stable"] is False


def test_sizes_come_from_the_right_windows_and_use_absolute_values():
    states = np.zeros((len(T), 16))
    states[1000, 6] = 9.0                  # t = 1 s, before the early window: ignored
    states[2000, 7] = -0.004               # t = 2 s, the first early sample
    states[10000, 8] = 9.0                 # between the windows: ignored
    states[20000, 8] = -0.003              # t = 20 s, the last late sample
    states[3000, 0] = 9.0                  # a position, not an angle: ignored
    result = kick_decay(T, states, KICK, EARLY, LATE)
    assert result["early"] == pytest.approx(0.004)
    assert result["late"] == pytest.approx(0.003)
    assert result["stable"] is True


def test_large_steady_oscillation_is_not_stable():
    states = wobble(0.0, size=0.5)
    states[T > 10, 6] *= 0.99              # late < early, but far bigger than the kick
    assert kick_decay(T, states, KICK, EARLY, LATE)["stable"] is False


# --- reading the threshold off a sweep ----------------------------------

def test_critical_delay_is_midway_between_last_stable_and_first_unstable():
    assert critical_delay([0, 1, 2, 3], [True, True, False, False]) == 1.5
    assert critical_delay([0, 1, 2, 3], [True, False, True, False]) == 0.5
    assert critical_delay([0, 1], [True, True]) is None
    with pytest.raises(ValueError):
        critical_delay([0, 1], [False, False])
