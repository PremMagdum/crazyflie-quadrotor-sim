"""Step 4c: run a body-rate step in the closed loop and measure it.

    python -m tools.rate_step --axis p --kp 1.3e-4
    python -m tools.rate_step --axis p --kp 5e-4 --kd 1e-5 --step 2.0
    python -m tools.rate_step --axis p --kp 5e-4 --ki 1e-3 --kd 1e-5 --step 2.0 --mismatch 1
    python -m tools.rate_step --axis r --kp 5e-4 --step 1.0 --hold 5e-4 1e-3 1e-5

The vehicle starts at hover. At t = 0 the chosen axis's rate setpoint steps from 0 to
--step [rad/s]; the other two rates are held at 0.

Gains: --kp/--ki/--kd are used on the stepped axis. The other two axes use the same gains,
unless --hold KP KI KD is given, which sets the gains of the two held axes.

Disturbance: --mismatch X makes rotor 1 (front-right) give X % more thrust than commanded,
from time --dist-at onward. Thrust goes as omega^2, so rotor 1's speed command is multiplied
by sqrt(1 + X/100). That disturbs all three axes, as a real mismatched rotor would.

This is a diagnostic for tuning the rate loop, not a pre-registered scenario: the rate loop
has no target in results.md A3. The working target and each tuning change are in results.md
Part C.

Prints the step metrics of the stepped rate (quadsim/metrics.py) and how long any rotor
command sat at a limit; saves a plot to outputs/rate_step/<axis>.png.

Note: with thrust held at m*g the vehicle tilts and loses height while it rotates. That is
expected here: only the rate is being measured.
"""

import argparse
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # draw to a file without opening a window
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from quadsim.controllers.cascade import RateLoop, RateModeController  # noqa: E402
from quadsim.metrics import step_metrics  # noqa: E402
from quadsim.params import load_vehicle  # noqa: E402
from quadsim.plant import hover_trim  # noqa: E402
from quadsim.sim import simulate  # noqa: E402

AXES = {"p": 0, "q": 1, "r": 2}
DT_CONTROL = 0.002            # 500 Hz, results.md A0
DEFAULT_OUTPUT = Path("outputs") / "rate_step"


def with_rotor_mismatch(controller, mismatch_pct, t_on, params):
    """Wrap a controller so that rotor 1 gives mismatch_pct % more thrust from t_on onward.

    Returns a new controller(t, x) -> omega_cmd, shape (4,) [rad/s]. Rotor 1's command is
    multiplied by sqrt(1 + mismatch_pct / 100), then clipped to the motor limits. The
    controller itself does not know about the mismatch: to it, this is a disturbance.
    """
    scale = math.sqrt(1.0 + mismatch_pct / 100.0)

    def disturbed_controller(t, x):
        omega_cmd = np.array(controller(t, x), dtype=float)   # a copy: don't change theirs
        if t >= t_on:
            omega_cmd[0] = min(omega_cmd[0] * scale, params.omega_max)
        return omega_cmd

    return disturbed_controller


def run_rate_step(axis, kp, ki=0.0, kd=0.0, step=0.5, duration=1.0, ss_window=0.2,
                  hold_gains=None, mismatch_pct=0.0, dist_at=0.0):
    """Simulate one rate step. Returns (times, states, commands, metrics, saturated_pct).

    hold_gains: (kp, ki, kd) for the two axes held at 0, or None to use the stepped
                axis's gains on all three.
    """
    params = load_vehicle()
    x0, _ = hover_trim(params)
    i = AXES[axis]
    setpoint = np.zeros(3)
    setpoint[i] = step

    def rate_setpoint(t):
        return setpoint          # the step is at t = 0, so it is on from the start

    gains = {}
    for name in AXES:
        if name == axis or hold_gains is None:
            gains[name] = (kp, ki, kd)
        else:
            gains[name] = tuple(hold_gains)

    controller = RateModeController(RateLoop(gains, DT_CONTROL), params, rate_setpoint)
    if mismatch_pct != 0.0:
        controller = with_rotor_mismatch(controller, mismatch_pct, dist_at, params)
    times, states, commands = simulate(x0, controller, params, duration,
                                       dt_control=DT_CONTROL)

    metrics = step_metrics(times, states[:, 9 + i], y0=0.0, r=step, ss_window=ss_window)
    at_limit = np.any((commands <= params.omega_min) | (commands >= params.omega_max), axis=1)
    saturated_pct = 100.0 * np.mean(at_limit)
    return times, states, commands, metrics, saturated_pct


def plot_rate_step(times, states, commands, axis, step, title, path, dist_at=None):
    """Two panels: the three body rates against the setpoint, and the rotor commands."""
    params = load_vehicle()
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 7), sharex=True)
    for name, i in AXES.items():
        ax1.plot(times, states[:, 9 + i], label=name)
    ax1.axhline(step, color="k", ls="--", lw=1, label=f"{axis} setpoint")
    ax1.axhspan(0.98 * step, 1.02 * step, color="0.85", label="2 % band")
    ax1.set_ylabel("body rate [rad/s]")
    ax1.grid(True)

    for k in range(4):
        ax2.step(times[:-1], commands[:, k], where="post", label=f"rotor {k + 1} command")
    ax2.axhline(params.omega_max, color="r", ls=":", lw=1, label="limits")
    ax2.axhline(params.omega_min, color="r", ls=":", lw=1)
    ax2.set_ylabel("rotor speed command [rad/s]")
    ax2.set_xlabel("time [s]")
    ax2.grid(True)

    if dist_at is not None:
        for ax in (ax1, ax2):
            ax.axvline(dist_at, color="m", ls="-.", lw=1, label="mismatch on")
    ax1.legend(loc="lower right")
    ax2.legend(loc="lower right", fontsize=8)

    fig.suptitle(title)
    fig.tight_layout()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--axis", choices=list(AXES), default="p")
    parser.add_argument("--kp", type=float, required=True, help="N m/(rad/s)")
    parser.add_argument("--ki", type=float, default=0.0, help="N m/rad")
    parser.add_argument("--kd", type=float, default=0.0, help="N m/(rad/s^2)")
    parser.add_argument("--hold", type=float, nargs=3, metavar=("KP", "KI", "KD"),
                        help="gains for the two axes held at 0 (default: same as stepped)")
    parser.add_argument("--step", type=float, default=0.5, help="rate step [rad/s]")
    parser.add_argument("--duration", type=float, default=1.0, help="run length [s]")
    parser.add_argument("--ss-window", type=float, default=0.2,
                        help="window for the steady-state error [s] (short runs need < 1 s)")
    parser.add_argument("--mismatch", type=float, default=0.0,
                        help="rotor 1 gives this %% more thrust than commanded")
    parser.add_argument("--dist-at", type=float, default=0.0,
                        help="time the mismatch starts [s]")
    args = parser.parse_args(argv)

    times, states, commands, m, sat = run_rate_step(
        args.axis, args.kp, args.ki, args.kd, args.step, args.duration, args.ss_window,
        hold_gains=args.hold, mismatch_pct=args.mismatch, dist_at=args.dist_at)

    gains_text = f"kp={args.kp:g} ki={args.ki:g} kd={args.kd:g}"
    dist_text = (f", rotor 1 +{args.mismatch:g} % thrust from {args.dist_at:g} s"
                 if args.mismatch else "")
    print(f"rate step {args.axis}: 0 -> {args.step} rad/s, {args.duration} s, "
          f"{gains_text}{dist_text}")
    if args.hold:
        print(f"  held axes: kp={args.hold[0]:g} ki={args.hold[1]:g} kd={args.hold[2]:g}")
    print(f"  rise time 10-90 %: {m['rise_time']:.4f} s")
    print(f"  2 % settling time: {m['settling_time']:.4f} s")
    print(f"  overshoot:         {m['overshoot_pct']:.2f} %")
    print(f"  ss error (last {args.ss_window} s): {m['ss_error']:.5f} rad/s "
          f"({100 * abs(m['ss_error']) / abs(args.step):.2f} % of the step)")
    print(f"  any rotor at a limit: {sat:.1f} % of the run")

    title = f"rate step {args.axis} 0 -> {args.step} rad/s, {gains_text}{dist_text}"
    path = DEFAULT_OUTPUT / f"{args.axis}.png"
    plot_rate_step(times, states, commands, args.axis, args.step, title, path,
                   dist_at=args.dist_at if args.mismatch else None)
    print(f"Saved {path}")


if __name__ == "__main__":
    main()
