"""Step 5d tests: sensor noise (quadsim/sensors.py) and the measurement in the main loop.

The statistics tests use large, DIFFERENT sigmas on the three groups (0.1, 0.2, 0.3) so that a
mix-up between groups shows. The real levels (config/sensors.yaml) are far smaller.
"""

import math

import numpy as np
import pytest

from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.sensors import NoiseLevels, load_noise, measure
from quadsim.sim import simulate

PARAMS = load_vehicle()
BIG = NoiseLevels(position=0.1, angles=0.2, rates=0.3)
NOISY = [0, 1, 2, 6, 7, 8, 9, 10, 11]
CLEAN = [3, 4, 5, 12, 13, 14, 15]


def some_state():
    return np.array([0.3, -0.2, 1.0, 0.5, -0.1, 0.05, 0.1, -0.05, 0.4, 0.2, -0.3, 0.1,
                     1900.0, 1901.0, 1899.0, 1900.5])


# --- the noise levels --------------------------------------------------------------------

def test_load_noise_matches_amendment_1():
    n = load_noise()
    assert n.position == pytest.approx(1.0e-3)
    assert n.angles == pytest.approx(8.0e-3)
    assert n.rates == pytest.approx(math.radians(0.1), rel=1e-3)


# --- measure: basic properties -----------------------------------------------------------

def test_measure_shape_and_new_array():
    x = some_state()
    keep = x.copy()
    m = measure(x, BIG, np.random.default_rng(1))
    assert m.shape == (16,)
    assert m is not x
    assert np.array_equal(x, keep)          # the true state is not changed


def test_measure_leaves_velocity_and_rotors_alone():
    x = some_state()
    m = measure(x, BIG, np.random.default_rng(1))
    assert np.array_equal(m[CLEAN], x[CLEAN])


def test_measure_changes_every_noisy_channel():
    x = some_state()
    m = measure(x, BIG, np.random.default_rng(1))
    assert np.all(m[NOISY] != x[NOISY])


def test_measure_zero_noise_is_perfect_sensing():
    x = some_state()
    m = measure(x, NoiseLevels(0.0, 0.0, 0.0), np.random.default_rng(1))
    assert np.array_equal(m, x)


def test_measure_same_seed_same_noise():
    x = some_state()
    a = measure(x, BIG, np.random.default_rng(5))
    b = measure(x, BIG, np.random.default_rng(5))
    assert np.array_equal(a, b)


def test_measure_fresh_noise_each_call():
    x = some_state()
    rng = np.random.default_rng(5)
    assert not np.array_equal(measure(x, BIG, rng), measure(x, BIG, rng))


def test_measure_does_not_use_the_global_generator():
    np.random.seed(0)
    before = np.random.random()
    np.random.seed(0)
    measure(some_state(), BIG, np.random.default_rng(3))
    assert np.random.random() == before


# --- measure: statistics over many calls -------------------------------------------------
# 20 000 draws: the sigma estimates are good to about 0.5 %, the means to about 0.007 sigma.

@pytest.fixture(scope="module")
def errors():
    x = some_state()
    rng = np.random.default_rng(21)
    return np.array([measure(x, BIG, rng) - x for _ in range(20_000)])


@pytest.mark.parametrize("cols, sigma", [([0, 1, 2], 0.1), ([6, 7, 8], 0.2),
                                         ([9, 10, 11], 0.3)])
def test_measure_sigma_per_group(errors, cols, sigma):
    for c in cols:
        assert np.std(errors[:, c]) == pytest.approx(sigma, rel=0.03)


def test_measure_noise_is_zero_mean(errors):
    for c, sigma in zip(NOISY, [0.1] * 3 + [0.2] * 3 + [0.3] * 3):
        assert abs(np.mean(errors[:, c])) < 0.03 * sigma


def test_measure_channels_independent(errors):
    c = np.corrcoef(errors[:, NOISY].T)
    off_diagonal = c[~np.eye(9, dtype=bool)]
    assert np.max(np.abs(off_diagonal)) < 0.05


# --- the measurement in the main loop ----------------------------------------------------

class RecordingController:
    """Returns the hover command and remembers every state it was given."""

    def __init__(self, omega):
        self.omega = omega
        self.seen = []

    def __call__(self, t, x):
        self.seen.append(np.array(x, copy=True))
        return self.omega


def test_simulate_without_sensor_unchanged():
    x0, w = hover_trim(PARAMS)
    x0[3] = 0.5
    a = simulate(x0, lambda t, x: w, PARAMS, t_end=0.05)
    b = simulate(x0, lambda t, x: w, PARAMS, t_end=0.05, sensor=None)
    for p, q in zip(a, b):
        assert np.array_equal(p, q)


def test_simulate_controller_sees_the_measurement():
    # sensor adds 1 to x: the controller must be given the true state + 1, every time
    x0, w = hover_trim(PARAMS)
    ctrl = RecordingController(w)
    _, states, _ = simulate(x0, ctrl, PARAMS, t_end=0.02, sensor=lambda x: x + 1.0)
    for k, seen in enumerate(ctrl.seen):
        assert np.array_equal(seen, states[2 * k] + 1.0)     # control every 2 physics steps


def test_simulate_stores_the_true_state():
    # the sensor must not leak into the plant: with a constant command the plant does exactly
    # the same whatever the sensor says
    x0, w = hover_trim(PARAMS)
    x0[3] = 0.5
    _, true_run, _ = simulate(x0, lambda t, x: w, PARAMS, t_end=0.05)
    _, sensed_run, _ = simulate(x0, lambda t, x: w, PARAMS, t_end=0.05,
                                sensor=lambda x: x + 100.0)
    assert np.array_equal(sensed_run, true_run)


def test_simulate_calls_sensor_once_per_control_step():
    x0, w = hover_trim(PARAMS)
    calls = []

    def sensor(x):
        calls.append(1)
        return x

    simulate(x0, lambda t, x: w, PARAMS, t_end=0.1, sensor=sensor)
    assert len(calls) == 50                                  # 500 Hz for 0.1 s


def test_simulate_with_measure_is_seeded():
    # the full chain with real noise levels: same seed, same run
    x0, w = hover_trim(PARAMS)
    levels = load_noise()

    def run(seed):
        rng = np.random.default_rng(seed)
        ctrl = RecordingController(w)
        simulate(x0, ctrl, PARAMS, t_end=0.02, sensor=lambda x: measure(x, levels, rng))
        return np.array(ctrl.seen)

    assert np.array_equal(run(4), run(4))
    assert not np.array_equal(run(4), run(5))
