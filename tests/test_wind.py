"""Step 5c tests: the wind generators (quadsim/disturbances.py) and wind in the main loop.

Random-gust model (results.md A0): each of wind x and y is first-order low-pass filtered white
noise with steady-state standard deviation sigma and time constant tau. Its autocorrelation is

    corr(w(t), w(t + s)) = exp(-s / tau)

so one tau apart the correlation is exp(-1) = 0.368. The statistics tests below check the
spread (sigma), the mean (0), that correlation, and that x and y are independent.
"""

import math

import numpy as np
import pytest

from quadsim.disturbances import random_wind, step_wind
from quadsim.integrator import rk4_step
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim, plant_derivative
from quadsim.sim import simulate

PARAMS = load_vehicle()


# --- step gust ---------------------------------------------------------------------------

def test_step_wind_shape():
    assert step_wind(100, 0.001, 0.05, [2.0, 0.0, 0.0]).shape == (100, 3)


def test_step_wind_off_then_on():
    w = step_wind(100, 0.01, 0.255, [2.0, -1.0, 0.5])
    # t_i = 0.01 i: steps 0..25 start before 0.255 s, steps 26..99 at or after it
    assert np.all(w[:26] == 0.0)
    assert np.all(w[26:] == np.array([2.0, -1.0, 0.5]))


def test_step_wind_on_from_the_start():
    w = step_wind(10, 0.001, 0.0, [1.0, 0.0, 0.0])
    assert np.all(w == np.array([1.0, 0.0, 0.0]))


def test_step_wind_after_the_run_is_never_on():
    assert np.all(step_wind(10, 0.001, 5.0, [1.0, 0.0, 0.0]) == 0.0)


# --- random gusts: basic properties ------------------------------------------------------

def test_random_wind_shape_and_no_vertical_wind():
    w = random_wind(500, 0.001, 1.0, 1.0, np.random.default_rng(1))
    assert w.shape == (500, 3)
    assert np.all(w[:, 2] == 0.0)


def test_random_wind_same_seed_same_wind():
    a = random_wind(1000, 0.001, 1.0, 1.0, np.random.default_rng(7))
    b = random_wind(1000, 0.001, 1.0, 1.0, np.random.default_rng(7))
    assert np.array_equal(a, b)


def test_random_wind_different_seed_different_wind():
    a = random_wind(1000, 0.001, 1.0, 1.0, np.random.default_rng(7))
    b = random_wind(1000, 0.001, 1.0, 1.0, np.random.default_rng(8))
    assert not np.allclose(a, b)


def test_random_wind_does_not_use_the_global_generator():
    np.random.seed(0)
    before = np.random.random()
    np.random.seed(0)
    random_wind(1000, 0.001, 1.0, 1.0, np.random.default_rng(3))
    assert np.random.random() == before


def test_random_wind_zero_sigma_is_still_air():
    assert np.all(random_wind(1000, 0.001, 0.0, 1.0, np.random.default_rng(1)) == 0.0)


def test_random_wind_starts_already_blowing():
    # Design choice: w[0] is drawn from the steady-state distribution N(0, sigma^2), so the
    # wind has the same statistics from t = 0. Over 2000 seeds the spread of w[0] must be sigma.
    # sigma = 2 so that sigma and sigma^2 (variance) differ.
    sigma = 2.0
    first = np.array([random_wind(1, 0.001, sigma, 1.0, np.random.default_rng(s))[0]
                      for s in range(2000)])
    assert np.all(first[:, 2] == 0.0)
    assert np.std(first[:, :2]) == pytest.approx(sigma, rel=0.06)


def test_random_wind_changes_smoothly():
    # a low-pass signal: one 1 ms step changes it by about sigma * sqrt(2 dt / tau) = 0.045 m/s,
    # not by about sigma as raw white noise would
    w = random_wind(20_000, 0.001, 1.0, 1.0, np.random.default_rng(2))
    jumps = np.diff(w[:, :2], axis=0)
    assert np.std(jumps) == pytest.approx(math.sqrt(2 * 0.001 / 1.0), rel=0.05)


# --- random gusts: statistics over a long run --------------------------------------------
# 4000 s at dt = 0.01 s is about 2000 independent tau-long pieces, so the estimates below are
# good to a few per cent. The first 10 % is dropped so the starting value does not matter.

@pytest.fixture(scope="module")
def long_wind():
    dt, tau, sigma = 0.01, 1.0, 1.5
    w = random_wind(400_000, dt, sigma, tau, np.random.default_rng(11))
    return w[40_000:], dt, tau, sigma


@pytest.mark.parametrize("axis", [0, 1])
def test_random_wind_sigma(long_wind, axis):
    w, _, _, sigma = long_wind
    assert np.std(w[:, axis]) == pytest.approx(sigma, rel=0.06)


@pytest.mark.parametrize("axis", [0, 1])
def test_random_wind_mean_zero(long_wind, axis):
    w, _, _, sigma = long_wind
    assert abs(np.mean(w[:, axis])) < 0.15 * sigma


@pytest.mark.parametrize("axis", [0, 1])
def test_random_wind_correlation_time(long_wind, axis):
    w, dt, tau, _ = long_wind
    lag = round(tau / dt)
    c = np.corrcoef(w[:-lag, axis], w[lag:, axis])[0, 1]
    assert c == pytest.approx(math.exp(-1.0), abs=0.06)


def test_random_wind_x_and_y_independent(long_wind):
    w, _, _, _ = long_wind
    assert abs(np.corrcoef(w[:, 0], w[:, 1])[0, 1]) < 0.1


# --- wind in the main loop ---------------------------------------------------------------

def test_simulate_without_wind_unchanged():
    # wind=None must give exactly the same run as before step 5c
    x0, w = hover_trim(PARAMS)
    x0[3] = 0.5
    a = simulate(x0, lambda t, x: w, PARAMS, t_end=0.05)
    b = simulate(x0, lambda t, x: w, PARAMS, t_end=0.05, wind=None)
    for p, q in zip(a, b):
        assert np.array_equal(p, q)


def test_simulate_zero_wind_is_still_air():
    x0, w = hover_trim(PARAMS)
    x0[3] = 0.5
    _, still, _ = simulate(x0, lambda t, x: w, PARAMS, t_end=0.05)
    _, zero, _ = simulate(x0, lambda t, x: w, PARAMS, t_end=0.05, wind=np.zeros((50, 3)))
    assert zero == pytest.approx(still, abs=1e-15)


def test_simulate_uses_wind_i_during_step_i():
    # a different wind on every step; the loop must match a hand-written RK4 loop that uses
    # wind[i] for the step from t_i to t_{i+1}
    x0, w = hover_trim(PARAMS)
    n, dt = 30, 0.001
    wind = np.zeros((n, 3))
    wind[:, 0] = np.linspace(0.0, 3.0, n)
    wind[:, 1] = -np.linspace(1.0, 0.0, n)
    _, states, _ = simulate(x0, lambda t, x: w, PARAMS, t_end=n * dt, wind=wind)

    x = x0.copy()
    for i in range(n):
        f = lambda t, s, u, p, wi=wind[i]: plant_derivative(t, s, u, p, wi)
        x = rk4_step(f, i * dt, x, w, dt, PARAMS)
        assert states[i + 1] == pytest.approx(x, rel=1e-12, abs=1e-15)


def test_simulate_wind_pushes_hovering_vehicle_downwind():
    # open-loop hover trim, 2 m/s wind along +x from the start: after 0.1 s it has started
    # to drift along +x and nothing else has moved
    x0, w = hover_trim(PARAMS)
    n = 100
    wind = step_wind(n, 0.001, 0.0, [2.0, 0.0, 0.0])
    _, states, _ = simulate(x0, lambda t, x: w, PARAMS, t_end=0.1, wind=wind)
    assert states[-1, 3] > 0.0
    assert states[-1, 0] > 0.0
    assert states[-1, [1, 4, 6, 7, 8]] == pytest.approx(np.zeros(5), abs=1e-12)


def test_simulate_rejects_wrong_wind_length():
    x0, w = hover_trim(PARAMS)
    with pytest.raises(ValueError):
        simulate(x0, lambda t, x: w, PARAMS, t_end=0.05, wind=np.zeros((49, 3)))
