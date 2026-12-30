"""Wind models (step 5c). Each returns the wind for a whole run, worked out before the run starts.

Both functions return an array `wind` of shape (n, 3) [m/s], in the INERTIAL frame:

    wind[i] = the wind velocity held CONSTANT during physics step i,
              that is from t_i = i * dt to t_{i+1} = (i + 1) * dt

(the same zero-order-hold idea as the rotor commands in quadsim/sim.py). The plant feels the
wind through the drag term in quadsim/dynamics.py (drag acts on velocity relative to the air).

Gust model (results.md A0):
    step gust:   constant wind switched on at a given time
    random gust: independent first-order low-pass filtered white noise on wind x and y,
                 steady-state standard deviation sigma, filter time constant tau, seeded.
                 Wind z stays 0.

Determinism: the random model takes a NumPy Generator (np.random.default_rng(seed)) as an
argument. It never uses the global np.random functions, so the same generator seed always gives
the same wind.
"""

import numpy as np


def step_wind(n: int, dt: float, start: float, velocity) -> np.ndarray:
    """A step gust: zero wind before `start`, then a constant `velocity` to the end.

    Args:
        n:        number of physics steps in the run
        dt:       physics step [s]
        start:    switch-on time [s]. Step i has the wind on if its start time t_i = i * dt
                  is >= start.
        velocity: wind velocity once on, 3 numbers (list or array) [m/s], inertial frame

    Returns:
        wind, shape (n, 3) [m/s]
    """

    wind = np.zeros((n, 3))

    for i in range(n):
        t = i * dt
        if t >= start:
            wind[i, :] = np.array(velocity)

    return wind


def random_wind(n: int, dt: float, sigma: float, time_constant: float,
                rng: np.random.Generator) -> np.ndarray:
    """Random gusts: first-order low-pass filtered white noise on wind x and y (z stays 0).

    Each of wind x and y is its own independent filtered-noise signal with steady-state
    standard deviation `sigma` and correlation time `time_constant`.

    Args:
        n:             number of physics steps in the run
        dt:            physics step [s]
        sigma:         steady-state standard deviation of wind x and of wind y [m/s]
        time_constant: filter time constant tau [s]
        rng:           NumPy random Generator; every random number comes from it

    Returns:
        wind, shape (n, 3) [m/s]; wind[:, 2] is all zero
    """

    a = np.exp(-dt / time_constant)
    wind = np.zeros((n, 3))
    wind[0, :2] = rng.normal(0, sigma, 2)
    

    for i in range(n-1):
        n_k = rng.standard_normal(2)
        wind[i+1, :2] = a * wind[i, :2] + sigma * np.sqrt(1 - a**2) * n_k

    return wind
