"""Control effort of the E1-E4 evaluation runs, from the saved run data (no new runs).

DESCRIPTIVE ONLY, labelled post-decision in results.md: control effort was planned as part
of the comparison but has no pre-registered row in results.md A3, so these numbers have no
pass limit and were chosen after the evaluation run (added on 2026-12-21).

Two numbers per run, from the rotor speed commands omega_cmd (one per control step):
    RMS deviation   sqrt(mean over control steps and rotors of (omega_cmd - omega_trim)^2)
                    [rad/s], and as % of omega_trim: how far from hover the controller
                    pushes the rotors (manoeuvring plus disturbance rejection plus noise)
    RMS activity    sqrt(mean over control steps and rotors of (change in omega_cmd from one
                    control step to the next)^2) [rad/s per step]: how much the command
                    jumps between steps, which here is mostly sensor noise passed through
omega_trim is the nominal hover trim (the controller's model; E1-E4 have no mismatch).

    python -m tools.control_effort                 # reads outputs/evaluation/<controller>/
"""

import argparse
import sys
from pathlib import Path

import numpy as np

from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from tools.evaluate import CONTROLLERS, DEFAULT_OUTPUT, SCENARIOS


def control_commands(commands):
    """The commands once per control step: rows 0, 2, 4, ... (each is held for two physics
    steps; checked)."""
    if not np.array_equal(commands[0::2], commands[1::2]):
        raise ValueError("commands are not held for exactly two physics steps")
    return commands[0::2]


def effort(commands, omega_trim) -> dict:
    """RMS deviation from trim and RMS step-to-step change of the commands (see above)."""
    cmd = control_commands(commands)
    deviation = cmd - omega_trim
    change = np.diff(cmd, axis=0)
    rms_dev = float(np.sqrt(np.mean(deviation ** 2)))
    return {"rms_deviation": rms_dev,
            "rms_deviation_pct": 100.0 * rms_dev / float(np.mean(omega_trim)),
            "rms_activity": float(np.sqrt(np.mean(change ** 2)))}


def table(results) -> str:
    lines = ["| Scenario | PID RMS deviation | LQR RMS deviation | PID RMS activity | "
             "LQR RMS activity |", "|---|---|---|---|---|"]
    for name in results["pid"]:
        p, q = results["pid"][name], results["lqr"][name]
        lines.append(f"| {name} | {p['rms_deviation']:.0f} rad/s ({p['rms_deviation_pct']:.1f} %) | "
                     f"{q['rms_deviation']:.0f} rad/s ({q['rms_deviation_pct']:.1f} %) | "
                     f"{p['rms_activity']:.0f} rad/s | {q['rms_activity']:.0f} rad/s |")
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args(argv)
    params = load_vehicle()
    _, omega_trim = hover_trim(params, np.array([0.0, 0.0, 1.0]))
    results = {c: {name: effort(np.load(args.output / c / name / "run.npz")["commands"],
                                omega_trim)
                   for name in SCENARIOS} for c in CONTROLLERS}
    print(table(results))
    return 0


if __name__ == "__main__":
    sys.exit(main())
