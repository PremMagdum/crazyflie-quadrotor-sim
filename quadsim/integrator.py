"""Fixed-step numerical integration (step 1d)."""

import numpy as np


def rk4_step(f, t: float, x: np.ndarray, u: np.ndarray, dt: float, params) -> np.ndarray:
    """Advance the state by one step of the classic 4th-order Runge-Kutta method.

    Works for any system x_dot = f(t, x, u, params), not just the quadrotor.

    Args:
        f:      the derivative function, called as f(t, x, u, params); returns an array
                with the same shape as x
        t:      current time [s]
        x:      current state, shape (n,)
        u:      input, held CONSTANT over the whole step (zero-order hold)
        dt:     step size [s]
        params: passed straight through to f

    Returns:
        the state at time t + dt, shape (n,). Must be a NEW array: x itself must not
        be changed.
    """
    k1 = f(t, x, u, params)
    k2 = f(t + dt / 2, x + dt / 2 * k1, u, params)
    k3 = f(t + dt / 2, x + dt / 2 * k2, u, params)
    k4 = f(t + dt, x + dt * k3, u, params)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

