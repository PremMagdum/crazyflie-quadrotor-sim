"""Step 1 physics checks (model verification).

Each check_* function runs one experiment on the model and returns the measured numbers.
tests/test_physics_checks.py asserts on them; running this file prints them for results.md:

    python -m tools.step1_checks
"""

import numpy as np
from scipy.integrate import solve_ivp

from quadsim.dynamics import rotation_matrix, state_derivative
from quadsim.integrator import rk4_step
from quadsim.params import load_vehicle, without_drag

DT = 1e-3  # physics step used in the simulator [s]


def simulate(f, x0, u, t_end, dt, params):
    """RK4 from t = 0 to t_end with constant input u. Returns (times, states), states (n, len(x0))."""
    n = round(t_end / dt)
    times = np.linspace(0.0, n * dt, n + 1)
    states = np.zeros((n + 1, len(x0)))
    states[0] = x0
    for i in range(n):
        states[i + 1] = rk4_step(f, times[i], states[i], u, dt, params)
    return times, states


def omega_only(t, w, u, params):
    """Just the rotational equation: w_dot for body rates w, with torque u[1:4].

    w_dot does not depend on position or attitude, so we can integrate it on its own. This
    avoids the Euler angles, which hit gimbal lock when the vehicle tumbles about body y.
    """
    x = np.zeros(12)
    x[9:12] = w
    return state_derivative(t, x, u, params)[9:12]


def check_free_fall(params, t_end=1.0):
    """No thrust from rest at z = 10 m. Returns (|z error|, |vz error|) vs z0 - g t^2/2, -g t."""
    x0 = np.zeros(12)
    x0[2] = 10.0
    _, X = simulate(state_derivative, x0, np.zeros(4), t_end, DT, params)
    g = params.gravity
    return abs(X[-1, 2] - (10.0 - 0.5 * g * t_end**2)), abs(X[-1, 5] - (-g * t_end))


def check_single_axis_torque(params, tau=1e-6, t_end=1.0):
    """Torque about one body axis from rest, no thrust. For each axis, returns the relative error
    of the final angle vs 0.5 (tau / I) t^2 (from rest, level, one axis: angle rate = body rate)."""
    errors = []
    for axis in range(3):
        u = np.zeros(4)
        u[1 + axis] = tau
        _, X = simulate(state_derivative, np.zeros(12), u, t_end, DT, params)
        expected = 0.5 * tau / params.inertia[axis, axis] * t_end**2
        errors.append(abs(X[-1, 6 + axis] - expected) / expected)
    return errors


def check_torque_free_conservation(params, t_end=2.0):
    """Torque-free spin about all three axes. Returns relative drift over t_end of
    (inertial angular momentum R I w, rotational kinetic energy 0.5 w.I.w)."""
    x0 = np.zeros(12)
    x0[2] = 1.0
    x0[9:12] = [1.0, 0.5, 3.0]
    _, X = simulate(state_derivative, x0, np.zeros(4), t_end, DT, params)

    def momentum(x):
        return rotation_matrix(*x[6:9]) @ params.inertia @ x[9:12]

    def energy(x):
        return 0.5 * x[9:12] @ params.inertia @ x[9:12]

    L0, L1 = momentum(X[0]), momentum(X[-1])
    E0, E1 = energy(X[0]), energy(X[-1])
    return np.linalg.norm(L1 - L0) / np.linalg.norm(L0), abs(E1 - E0) / E0


def check_intermediate_axis(params, spin=10.0, nudge=1e-2, t_end=25.0):
    """Spin at `spin` rad/s about each body axis in turn, with a small nudge on the other two.

    Returns a dict per axis: min of the main rate over the run (a flip shows as a sign change)
    and the time the main rate first changes sign (None if it never does).
    """
    out = {}
    for axis, name in enumerate("xyz"):
        w0 = np.full(3, nudge)
        w0[axis] = spin
        t, W = simulate(omega_only, w0, np.zeros(4), t_end, DT, params)
        flipped = np.nonzero(W[:, axis] < 0)[0]
        out[name] = {"min_rate": W[:, axis].min(),
                     "flip_time": t[flipped[0]] if len(flipped) else None,
                     "times": t, "rates": W}
    return out


def manoeuvre(params):
    """A 2 s test manoeuvre: moving and spinning, thrust 5 % over weight, torques on all axes."""
    x0 = np.zeros(12)
    x0[2] = 1.0
    x0[3:6] = [0.5, -0.3, 0.2]
    x0[9:12] = [0.5, -0.4, 1.0]
    u = np.array([1.05 * params.mass * params.gravity, 1e-6, -8e-7, 3e-7])
    return x0, u, 2.0


def reference_solution(params):
    """The manoeuvre solved by SciPy's adaptive 8th-order solver at very tight tolerances."""
    x0, u, t_end = manoeuvre(params)
    sol = solve_ivp(lambda t, x: state_derivative(t, x, u, params), (0.0, t_end), x0,
                    method="DOP853", rtol=1e-13, atol=1e-13)
    return sol.y[:, -1]


def check_rk4_vs_solve_ivp(params):
    """Max |difference| over all 12 states at t = 2 s between RK4 (dt = 1 ms) and solve_ivp."""
    x0, u, t_end = manoeuvre(params)
    _, X = simulate(state_derivative, x0, u, t_end, DT, params)
    return np.max(np.abs(X[-1] - reference_solution(params)))


def check_convergence(params, dts=(0.02, 0.01, 0.005)):
    """RK4 error vs solve_ivp for several dt. Returns (errors, ratios between successive dts)."""
    x0, u, t_end = manoeuvre(params)
    ref = reference_solution(params)
    errors = [np.max(np.abs(simulate(state_derivative, x0, u, t_end, dt, params)[1][-1] - ref))
              for dt in dts]
    ratios = [errors[i] / errors[i + 1] for i in range(len(errors) - 1)]
    return errors, ratios


if __name__ == "__main__":
    p = without_drag(load_vehicle())    # step 1 verified the drag-free model (results.md Part B)
    print("free fall (1 s): |z err|, |vz err| =", check_free_fall(p))
    print("single-axis torque (1 s): relative angle error x, y, z =", check_single_axis_torque(p))
    print("torque-free (2 s): relative drift of L, E =", check_torque_free_conservation(p))
    from tools.plots import plot_body_rates, plot_states
    for name, r in check_intermediate_axis(p).items():
        print(f"spin about {name}: min rate {r['min_rate']:.4f} rad/s, first flip at {r['flip_time']}")
        plot_body_rates(r["times"], r["rates"], f"Torque-free spin about body {name} (10 rad/s)",
                        f"outputs/step1/spin_about_{name}.png")
    x0, u, t_end = manoeuvre(p)
    plot_states(*simulate(state_derivative, x0, u, t_end, DT, p), "Step 1 test manoeuvre (2 s)",
                "outputs/step1/manoeuvre.png")
    print("plots saved in outputs/step1/")
    print("RK4 vs solve_ivp (2 s manoeuvre): max |diff| =", check_rk4_vs_solve_ivp(p))
    errs, ratios = check_convergence(p)
    print("convergence: errors", errs, "ratios", ratios)
