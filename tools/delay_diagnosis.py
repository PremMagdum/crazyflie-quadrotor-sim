"""Step 10: why the LQR's critical delay was not the one D4 predicted (results.md F3).

    python -m tools.delay_diagnosis

D4 broke the loop of the DESIGN model, u = -K x, which feeds back the real rotor speeds. The
controller that flies (quadsim/controllers/lqr.py) has no rotor-speed measurement: it runs the
motor model on its own commands. With a delay between controller and motors, measured rotor
speeds would arrive late, but the estimate does not. Two independent checks:

1. Margins recalculated with the estimate (and the velocity filter) in the controller.
2. The F1 kick test repeated with the LQR given the true rotor speeds instead of its estimate.
"""

import math
import sys
from pathlib import Path

import numpy as np

from quadsim.lqr_weights import load_lqr_weights
from quadsim.margins import virtual_input_matrix
from quadsim.metrics import kick_decay
from quadsim.params import load_vehicle
from quadsim.scenarios import load_scenario
from quadsim.sim import simulate
from tools.delay_sweep import EARLY, KICK, KICK_DURATION, LATE, critical_delay, run_all
from tools.freeze import check_freeze, git_state
from tools.run_scenario import make_controller

DESIGN_FILE = Path("matlab") / "lqr_design.npz"
CHANNELS = ["T", "tau_x", "tau_y", "tau_z"]
VELOCITY, ROTORS = slice(3, 6), slice(12, 16)          # columns of K
W = np.logspace(-2, 3.5, 20000)                        # [rad/s]


def lqr_loop_response(channel, estimate, velocity_filter, w=W):
    """L(jw) of the LQR broken at one virtual input, the other three closed, shape (len(w),).

    estimate:        True = rotor speeds from the controller's own motor model,
                     False = measured rotor speeds (the D4 loop)
    velocity_filter: include the low-pass on the velocity estimate

    With the estimate, omega_hat = u / (tau s + 1), so u = -K_x x - K_w u / (tau s + 1), which
    rearranges to u = -(I + K_w / (tau s + 1))^-1 K_x x.
    """
    params = load_vehicle()
    d = np.load(DESIGN_FILE)
    A, B = d["A_design"], d["B_design"]
    J = virtual_input_matrix(params, d["omega_trim"])
    B_v = B @ np.linalg.inv(J)
    tau_filter = load_lqr_weights()["velocity_filter_tau"]
    others = [i for i in range(4) if i != channel]
    L = np.empty(len(w), dtype=complex)
    for k, freq in enumerate(w):
        s = 1j * freq
        K = d["K"].astype(complex)
        if velocity_filter:
            K[:, VELOCITY] /= tau_filter * s + 1
        if estimate:
            K_w = K[:, ROTORS].copy()
            K[:, ROTORS] = 0
            K = np.linalg.solve(np.eye(4) + K_w / (params.motor_time_constant * s + 1), K)
        full = J @ K @ np.linalg.solve(s * np.eye(len(A)) - A, B_v)      # all channels broken
        # close the other three: 1 + L = det(I + full) / det(I + full without this channel)
        L[k] = (np.linalg.det(np.eye(4) + full)
                / np.linalg.det(np.eye(3) + full[np.ix_(others, others)])) - 1
    return L


def smallest_delay_margin(L, w=W):
    """(delay margin [ms], phase margin [deg], gain crossover [rad/s]) at the crossover that
    allows the least delay."""
    log_gain = np.log(np.abs(L))
    found = []
    for i in np.nonzero(log_gain[:-1] * log_gain[1:] < 0)[0]:
        pm = (math.degrees(np.angle(L[i])) + 180.0) % 360.0
        found.append((1000 * math.radians(pm) / w[i], pm, w[i]))
    return min(found)


def lower_gain_margin(L):
    """Largest factor below 1 at which the loop gain reaches instability; 0.0 if none."""
    cross = np.nonzero((L.imag[:-1] * L.imag[1:] < 0) & (L.real[:-1] < 0))[0]
    return max([1 / abs(L[i]) for i in cross if abs(L[i]) > 1], default=0.0)


def true_rotor_kick(job):
    """The F1 kick test with the LQR; job = (true_rotors, delay_ms). Returns stable or not."""
    true_rotors, delay_ms = job
    params = load_vehicle()
    scenario = load_scenario("check_hover")
    x0 = scenario.initial_state(params)
    x0[6:9] = KICK
    lqr = make_controller("lqr", scenario, params)

    def controller(t, x):
        if true_rotors:
            lqr.cmd_prev = None                    # switches the controller's estimate off ...
            lqr.omega_hat = x[ROTORS].copy()       # ... and gives it the real rotor speeds
        return lqr(t, x)

    times, states, _ = simulate(x0, controller, params, KICK_DURATION, delay=delay_ms / 1000)
    return kick_decay(times, states, KICK, EARLY, LATE)["stable"]


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    check_freeze()
    lines = [f"commit {git_state()}", "",
             "| Channel | Rotor speeds | Velocity filter | Gain crossover | Phase margin | "
             "Delay margin | Lower GM |", "|---|---|---|---|---|---|---|"]
    cases = [(c, e, f) for c in range(4) for e, f in ((False, False), (True, False), (True, True))]
    for (c, e, f), L in zip(cases, run_all_loops(cases)):
        dm, pm, w_gc = smallest_delay_margin(L)
        gm = lower_gain_margin(L)
        lines.append(f"| {CHANNELS[c]} | {'estimated' if e else 'measured (D4)'} | "
                     f"{'yes' if f else 'no'} | {w_gc:.1f} rad/s | {pm:.1f}° | {dm:.1f} ms | "
                     f"{f'{gm:.3f}' if gm else 'none'} |")
    lines.append("")
    delays = list(range(0, 31))
    jobs = [(true_rotors, d) for true_rotors in (True, False) for d in delays]
    stable = dict(zip(jobs, run_all(true_rotor_kick, jobs)))
    for true_rotors in (True, False):
        critical = critical_delay(delays, [stable[true_rotors, d] for d in delays])
        lines.append(f"Simulated critical delay, LQR with {'true' if true_rotors else 'estimated'}"
                     f" rotor speeds: {critical:.1f} ms")
    text = "\n".join(lines)
    print(text)
    out = Path("outputs") / "delay" / "diagnosis.md"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text + "\n", encoding="utf-8")
    return 0


def _loop(case):
    return lqr_loop_response(*case)


def run_all_loops(cases):
    return run_all(_loop, cases)


if __name__ == "__main__":
    sys.exit(main())
