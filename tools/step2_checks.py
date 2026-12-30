"""Step 2 checks: the plant with rotors, open loop (no controller).

Each check_* function runs one experiment and returns the measured numbers.
tests/test_step2_checks.py asserts on them; running this file prints them for results.md and
saves plots in outputs/step2/:

    python -m tools.step2_checks
"""

import numpy as np

from quadsim.integrator import rk4_step
from quadsim.params import load_vehicle, without_drag
from quadsim.plant import hover_trim, plant_derivative
from quadsim.rotors import inverse_mixer

DT = 1e-3  # physics step [s]
DEG = np.pi / 180


def simulate_plant(x0, omega_cmd, t_end, params, dt=DT):
    """RK4 on the 16-state plant with a constant rotor command. Returns (times, states)."""
    n = round(t_end / dt)
    times = np.linspace(0.0, n * dt, n + 1)
    states = np.zeros((n + 1, 16))
    states[0] = x0
    for i in range(n):
        states[i + 1] = rk4_step(plant_derivative, times[i], states[i], omega_cmd, dt, params)
    return times, states


def check_open_loop_hover(params, t_end=5.0):
    """Start exactly at the hover trim, command the trim: max deviation over t_end of
    (position [m], angles [rad])."""
    x_trim, omega_trim = hover_trim(params)
    _, X = simulate_plant(x_trim, omega_trim, t_end, params)
    return (np.max(np.abs(X[:, 0:3] - x_trim[0:3])), np.max(np.abs(X[:, 6:9])))


def check_tilted_hover_drifts(params, tilt_deg=1.0, t_end=5.0):
    """Start at the trim but rolled by tilt_deg. With no torque the tilt stays, so the
    thrust pushes sideways: y(t) = -1/2 g sin(tilt) t^2 exactly (and z sinks slightly).
    Returns (y at t_end, the formula's value, the run's times and states)."""
    x0, omega_trim = hover_trim(params)
    x0[6] = tilt_deg * DEG
    t, X = simulate_plant(x0, omega_trim, t_end, params)
    expected_y = -0.5 * params.gravity * np.sin(tilt_deg * DEG) * t_end**2
    return X[-1, 1], expected_y, t, X


def check_rotor_mismatch_diverges(params, extra=1.0, t_end=3.0):
    """Command rotor 1 just `extra` rad/s above trim (0.05 %). Returns (max tilt [deg],
    max horizontal distance from start [m]) over t_end, and the run."""
    x0, omega_trim = hover_trim(params)
    omega_cmd = omega_trim.copy()
    omega_cmd[0] += extra
    t, X = simulate_plant(x0, omega_cmd, t_end, params)
    tilt = np.degrees(np.max(np.abs(X[:, 6:8])))
    drift = np.max(np.hypot(X[:, 0] - x0[0], X[:, 1] - x0[1]))
    return tilt, drift, t, X


def check_roll_torque_from_mixer(params, tau_x=1e-5):
    """Ask the inverse mixer for hover thrust plus a roll torque tau_x [N m].
    Returns (p_dot if the rotors were ALREADY at those speeds, tau_x / Ixx,
             p_dot at the first instant when the rotors start from trim and are only COMMANDED)."""
    x_trim, _ = hover_trim(params)
    omega_cmd = inverse_mixer(np.array([params.mass * params.gravity, tau_x, 0.0, 0.0]), params)
    x_at_speed = x_trim.copy()
    x_at_speed[12:] = omega_cmd
    p_dot_at_speed = plant_derivative(0.0, x_at_speed, omega_cmd, params)[9]
    p_dot_commanded = plant_derivative(0.0, x_trim, omega_cmd, params)[9]
    return p_dot_at_speed, tau_x / params.inertia[0, 0], p_dot_commanded


def check_saturation_with_lag(params, t_end=1.0):
    """Ask for far too much thrust from hover: max rotor speed reached over t_end [rad/s]
    (must not exceed omega_max) and the final speed."""
    x0, _ = hover_trim(params)
    omega_cmd = inverse_mixer(np.array([10.0, 0.0, 0.0, 0.0]), params)
    _, X = simulate_plant(x0, omega_cmd, t_end, params)
    return np.max(X[:, 12:]), X[-1, 12]


if __name__ == "__main__":
    from tools.plots import plot_states
    p = without_drag(load_vehicle())    # step 2 verified the drag-free model (results.md Part B)
    print("open-loop hover (5 s): max position dev [m], max angle [rad] =", check_open_loop_hover(p))
    y, y_exp, t, X = check_tilted_hover_drifts(p)
    print(f"1 deg roll (5 s): y = {y:.6f} m, formula {y_exp:.6f} m")
    plot_states(t, X[:, :12], "Open loop: hover trim rolled by 1 deg", "outputs/step2/tilted_hover.png")
    tilt, drift, t, X = check_rotor_mismatch_diverges(p)
    print(f"rotor 1 +1 rad/s (3 s): max tilt {tilt:.1f} deg, max horizontal drift {drift:.3f} m")
    plot_states(t, X[:, :12], "Open loop: rotor 1 commanded +1 rad/s above trim",
                "outputs/step2/rotor_mismatch.png")
    print("roll torque via mixer: p_dot at speed, tau/Ixx, p_dot when only commanded =",
          check_roll_torque_from_mixer(p))
    print("saturation with lag (1 s): max speed, final speed =", check_saturation_with_lag(p),
          "omega_max =", p.omega_max)
    print("plots saved in outputs/step2/")
