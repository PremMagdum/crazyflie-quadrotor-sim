"""Step 7d: gain and phase margins of both controllers, and Bode plots for the README
(results.md Amendment 3, item 9). Reported, not pass/fail.

    python -m tools.margins                         # table + outputs/margins/bode.png

The loop transfer functions L(s) are in quadsim/margins.py. This file only reads the
margins off them and draws the plots. Margins from a frequency sweep:
    gain crossover   |L(jw)| = 1;    phase margin  PM = 180 deg + angle L(jw) there
    phase crossover  angle L(jw) = -180 deg (mod 360);   gain margin = 1 / |L(jw)| there
        upper GM  (> 1): how much the loop gain can RISE before instability
        lower GM  (< 1): how much it can FALL (loops with integrators can have one)
    delay margin     PM [rad] / w_gc: extra pure delay the loop can take
The controller runs at 500 Hz with a zero-order hold, which acts like a delay of half a
sample (1 ms) on the continuous model: it costs w_gc x 1 ms [rad] of phase. "PM with ZOH"
subtracts that.
"""

import argparse
import math
import sys
from pathlib import Path

import control
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.optimize import brentq  # noqa: E402

DT_CONTROL = 0.002                      # [s] 500 Hz
ZOH_DELAY = DT_CONTROL / 2              # [s] half a sample
W_MIN, W_MAX, N_GRID = 1e-3, 1e4, 20000
DESIGN_FILE = Path("matlab") / "lqr_design.npz"
DEFAULT_OUTPUT = Path("outputs") / "margins"

# Plot colours: default categorical slots 1 and 2 (validated pair), text and grid inks.
PID_COLOUR, LQR_COLOUR = "#257de0", "#f47230"
TEXT, TEXT_2, GRID = "#191919", "#666666", "#e0e0e0"


def response(L, w):
    """Complex L(jw) for an array of frequencies."""
    return np.squeeze(control.frequency_response(L, w).complex)


def _crossings(f, w, max_jump=math.inf):
    """Frequencies where f (evaluated on the grid w) crosses zero: grid points where it is
    exactly 0, and sign changes between neighbours refined by brentq on log w. A sign change
    with a jump of max_jump or more is skipped (the wrap of an angle, not a crossing)."""
    values = np.array([f(x) for x in w])
    roots = [float(x) for x in w[values == 0.0]]
    for i in np.nonzero(values[:-1] * values[1:] < 0)[0]:
        if abs(values[i + 1] - values[i]) >= max_jump:
            continue
        roots.append(math.exp(brentq(lambda lw: f(math.exp(lw)), math.log(w[i]),
                                     math.log(w[i + 1]), xtol=1e-12)))
    return sorted(roots)


def margin_report(L, delay=ZOH_DELAY, w=None) -> dict:
    """Margins of a loop transfer function L (negative-feedback convention). Returns
    gain_margin_upper, gain_margin_lower (factors; inf / 0.0 if none), phase_margin_deg,
    w_gain_crossover, w_phase_crossover (list), delay_margin_ms, phase_margin_zoh_deg,
    closed_loop_stable."""
    w = np.logspace(math.log10(W_MIN), math.log10(W_MAX), N_GRID) if w is None else w

    def value(x):
        return complex(np.squeeze(L(1j * x)))

    def log_gain(x):
        return math.log(abs(value(x)))

    def phase_from_180(x):                      # angle + 180, wrapped into (-180, 180]
        return (math.degrees(np.angle(value(x))) + 180.0 + 180.0) % 360.0 - 180.0

    gain_crossovers = _crossings(log_gain, w)
    phase_crossovers = _crossings(phase_from_180, w, max_jump=180.0)

    pms = [(phase_from_180(x), x) for x in gain_crossovers]
    pm, w_gc = min(pms) if pms else (math.inf, math.nan)
    gms = [1.0 / abs(value(x)) for x in phase_crossovers]
    upper = min([g for g in gms if g > 1.0], default=math.inf)
    lower = max([g for g in gms if g < 1.0], default=0.0)
    # A sum of transfer functions keeps common factors, which closing the loop turns into
    # pole-zero pairs that are not real poles: cancel them first. State-space feedback adds
    # no such pairs (and minreal on state space would need slycot).
    if isinstance(L, control.TransferFunction):
        L = control.minreal(L, verbose=False)
    poles = control.poles(control.feedback(L, 1))
    return {"gain_margin_upper": upper, "gain_margin_lower": lower,
            "phase_margin_deg": pm, "w_gain_crossover": w_gc,
            "w_phase_crossover": phase_crossovers,
            "delay_margin_ms": (1000.0 * math.radians(pm) / w_gc) if pms else math.inf,
            "phase_margin_zoh_deg": (pm - math.degrees(w_gc * delay)) if pms else math.inf,
            "closed_loop_stable": bool(np.all(poles.real < 0))}


def db(factor):
    if factor == math.inf:
        return "∞"
    if factor == 0.0:
        return "none"
    return f"{factor:.2f} ({20 * math.log10(factor):+.1f} dB)"


def margin_table(loops: dict) -> str:
    """Markdown table, one line per named loop."""
    lines = ["| Loop | Gain crossover | Phase margin | PM with ZOH (1 ms) | Delay margin | "
             "Upper GM | Lower GM | Closed loop stable |", "|---|---|---|---|---|---|---|---|"]
    for name, L in loops.items():
        m = margin_report(L)
        lines.append(f"| {name} | {m['w_gain_crossover']:.2f} rad/s | "
                     f"{m['phase_margin_deg']:.1f}° | {m['phase_margin_zoh_deg']:.1f}° | "
                     f"{m['delay_margin_ms']:.1f} ms | {db(m['gain_margin_upper'])} | "
                     f"{db(m['gain_margin_lower'])} | {'yes' if m['closed_loop_stable'] else 'NO'} |")
    return "\n".join(lines)


def build_loops():
    """Every loop in Amendment 3 item 9, from the frozen gains and the saved design."""
    from quadsim.gains import load_pid_gains
    from quadsim.margins import (lqr_loop, pid_altitude_loop, pid_roll_loop, pid_yaw_loop,
                                 virtual_input_matrix)
    from quadsim.params import load_vehicle

    params, gains = load_vehicle(), load_pid_gains()
    d = np.load(DESIGN_FILE)
    J = virtual_input_matrix(params, d["omega_trim"])
    lqr = {name: lqr_loop(d["A_design"], d["B_design"], d["K"], J, i)
           for i, name in enumerate(["T", "tau_x", "tau_y", "tau_z"])}
    pid = {"altitude (T)": pid_altitude_loop(gains, params),
           "roll, position mode (tau_x)": pid_roll_loop(gains, params, position_loop=True),
           "roll, attitude mode (tau_x)": pid_roll_loop(gains, params, position_loop=False),
           "yaw (tau_z)": pid_yaw_loop(gains, params)}
    return pid, lqr


def bode_figure(pairs, path):
    """Magnitude (top) and phase (bottom) per channel, PID and LQR on each panel.
    pairs: list of (title, L_pid, L_lqr)."""
    w = np.logspace(-2, 3, 2000)
    fig, axes = plt.subplots(2, len(pairs), figsize=(4.2 * len(pairs), 6.4), sharex=True)
    for col, (title, L_pid, L_lqr) in enumerate(pairs):
        mag_ax, ph_ax = axes[0, col], axes[1, col]
        for L, colour, label in ((L_pid, PID_COLOUR, "PID"), (L_lqr, LQR_COLOUR, "LQR")):
            r = response(L, w)
            phase = np.degrees(np.unwrap(np.angle(r)))
            m = margin_report(L)
            # Shift the unwrapped phase by a multiple of 360 deg so that, at the gain
            # crossover, it lies in (-360, 0]: then the phase margin is read against the
            # -180 deg line drawn on the plot.
            if math.isfinite(m["w_gain_crossover"]):
                at_gc = np.interp(math.log(m["w_gain_crossover"]), np.log(w), phase)
                phase -= 360.0 * math.ceil(at_gc / 360.0)
            mag_ax.semilogx(w, 20 * np.log10(np.abs(r)), color=colour, linewidth=2, label=label)
            ph_ax.semilogx(w, phase, color=colour, linewidth=2, label=label)
            if math.isfinite(m["w_gain_crossover"]):
                mag_ax.plot(m["w_gain_crossover"], 0.0, "o", color=colour, markersize=8,
                            markeredgecolor="white", markeredgewidth=2)
        mag_ax.axhline(0.0, color=TEXT_2, linewidth=0.8)
        ph_ax.axhline(-180.0, color=TEXT_2, linewidth=0.8, linestyle=":")
        mag_ax.set_title(title, color=TEXT, fontsize=11)
        ph_ax.set_xlabel("frequency [rad/s]", color=TEXT_2)
        for ax in (mag_ax, ph_ax):
            ax.grid(True, which="major", color=GRID, linewidth=0.6)
            ax.tick_params(colors=TEXT_2)
            for spine in ax.spines.values():
                spine.set_color(GRID)
        mag_ax.set_ylim(-80, 80)
    axes[0, 0].set_ylabel("|L(jω)| [dB]", color=TEXT_2)
    axes[1, 0].set_ylabel("phase of L(jω) [deg]", color=TEXT_2)
    axes[0, 0].legend(frameon=False, labelcolor=TEXT)
    fig.suptitle("Loop transfer functions at the plant input (linear hover model); "
                 "dots = gain crossover", color=TEXT, fontsize=11)
    fig.tight_layout()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--out", type=Path, help="also write the markdown tables here")
    args = parser.parse_args(argv)
    sys.stdout.reconfigure(encoding="utf-8")      # degree and infinity signs, also in a pipe
    pid, lqr = build_loops()
    text = ("PID (hand-built loops):\n\n" + margin_table(pid)
            + "\n\nLQR (LQI design, one virtual channel broken, the others closed):\n\n"
            + margin_table(lqr))
    print(text)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
    pairs = [("thrust T (altitude)", pid["altitude (T)"], lqr["T"]),
             ("roll torque τx", pid["roll, position mode (tau_x)"], lqr["tau_x"]),
             ("yaw torque τz", pid["yaw (tau_z)"], lqr["tau_z"])]
    bode_figure(pairs, args.output / "bode.png")
    print(f"\nBode plot: {args.output / 'bode.png'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
