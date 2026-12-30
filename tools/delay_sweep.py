"""Step 10: does the simulation agree with the calculated delay margins? (results.md Part F)

    python -m tools.delay_sweep kick     # F1: small kick at hover, delay 0-60 ms in 1 ms steps
    python -m tools.delay_sweep t5       # F2: T5 with noise and random gusts, seeds 1-10

Both controllers are the frozen ones (the freeze check runs first) and are not told about the
delay. The delay itself is in quadsim/sim.py and the stability rules are in quadsim/metrics.py
(kick_decay for F1, stability_check for F2). This file only loops over the runs and prints.
The runs don't depend on each other, so they are shared out over several processes; each run
is seeded on its own, so the order they finish in cannot change a result.
Tables are also written to outputs/delay/ (not committed).
"""

import argparse
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from quadsim.metrics import kick_decay, stability_check
from quadsim.params import load_vehicle
from quadsim.scenarios import load_scenario
from quadsim.sim import simulate
from tools.freeze import check_freeze, git_state
from tools.run_scenario import DT_CONTROL, DT_PHYSICS, make_controller, run

CONTROLLERS = ("pid", "lqr")
OUTPUT = Path("outputs") / "delay"

# F1 settings (results.md F0)
KICK = np.deg2rad(1.0)                     # start error on roll, pitch and yaw [rad]
KICK_DURATION = 20.0                       # [s]
EARLY, LATE = (2.0, 4.0), (18.0, 20.0)     # windows compared by kick_decay [s]
KICK_DELAYS_MS = range(0, 61)
# Smallest D4 delay margin of each controller, less 1 ms for the zero-order hold [ms]
PREDICTED_MS = {"pid": 36.6 - 1.0, "lqr": 15.0 - 1.0}
TOLERANCE = 0.20                           # agreement = within 20 % of the prediction

# F2 settings (results.md F0)
T5_DELAYS_MS = range(0, 45, 5)
T5_SEEDS = range(1, 11)


def critical_delay(delays_ms, stable):
    """Midpoint between the last delay of the unbroken stable run from zero and the first
    unstable one [ms]; None if every delay was stable. ValueError if the first is unstable."""
    if not stable[0]:
        raise ValueError("unstable at the smallest delay: there is no threshold to read")
    for i, ok in enumerate(stable):
        if not ok:
            return (delays_ms[i - 1] + delays_ms[i]) / 2
    return None


def run_all(function, jobs):
    """[function(job) for job in jobs], several at a time, results in the order of jobs.
    Leaves two processor cores free so the computer stays usable."""
    workers = min(8, max(1, (os.cpu_count() or 1) - 2))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(function, jobs))


def kick_run(job):
    """One F1 run, job = (controller, delay_ms): hover with a 1 deg error on every angle,
    no noise, no wind."""
    controller, delay_ms = job
    params = load_vehicle()
    scenario = load_scenario("check_hover")
    x0 = scenario.initial_state(params)
    x0[6:9] = KICK
    ctrl = make_controller(controller, scenario, params)
    times, states, _ = simulate(x0, ctrl, params, KICK_DURATION, dt_physics=DT_PHYSICS,
                                dt_control=DT_CONTROL, delay=delay_ms / 1000)
    return kick_decay(times, states, KICK, EARLY, LATE)


def t5_run(job):
    """One F2 run, job = (controller, delay_ms, seed): T5 with noise and random gusts."""
    controller, delay_ms, seed = job
    times, states, _, refs = run("T5", controller=controller, effects="all", wind="random",
                                 seed=seed, save=False, delay=delay_ms / 1000)
    return stability_check(times, states, refs, "position")


def kick_sweep():
    lines = ["| Delay [ms] | " + " | ".join(f"{c.upper()} early / late [deg] | {c.upper()} "
                                             "stable" for c in CONTROLLERS) + " |",
             "|---|---|---|---|---|"]
    delays = list(KICK_DELAYS_MS)
    jobs = [(c, d) for c in CONTROLLERS for d in delays]
    by_job = dict(zip(jobs, run_all(kick_run, jobs)))
    results = {c: [by_job[c, d] for d in delays] for c in CONTROLLERS}
    for i, d in enumerate(delays):
        cells = []
        for c in CONTROLLERS:
            r = results[c][i]
            cells.append(f"{np.degrees(r['early']):.3g} / {np.degrees(r['late']):.3g} | "
                         f"{'yes' if r['stable'] else 'NO'}")
        lines.append(f"| {d} | " + " | ".join(cells) + " |")
    lines.append("")
    for c in CONTROLLERS:
        measured = critical_delay(delays, [r["stable"] for r in results[c]])
        predicted = PREDICTED_MS[c]
        if measured is None:
            lines.append(f"{c.upper()}: stable at every delay tried; predicted {predicted:.1f} ms"
                         " -> outside")
            continue
        gap = (measured - predicted) / predicted
        lines.append(f"{c.upper()}: critical delay {measured:.1f} ms, predicted {predicted:.1f} "
                     f"ms, gap {100 * gap:+.1f} % -> "
                     f"{'agrees' if abs(gap) <= TOLERANCE else 'outside'} (limit 20 %)")
    return "\n".join(lines)


def t5_sweep():
    lines = ["| Delay [ms] | PID stable | PID largest tilt [deg] | LQR stable | "
             "LQR largest tilt [deg] |", "|---|---|---|---|---|"]
    jobs = [(c, d, seed) for d in T5_DELAYS_MS for c in CONTROLLERS for seed in T5_SEEDS]
    by_job = dict(zip(jobs, run_all(t5_run, jobs)))
    for d in T5_DELAYS_MS:
        cells = []
        for c in CONTROLLERS:
            checks = [by_job[c, d, seed] for seed in T5_SEEDS]
            tilt = np.degrees(max(k["max_tilt"] for k in checks))
            cells.append(f"{sum(k['stable'] for k in checks)} of {len(checks)} | {tilt:.1f}")
        lines.append(f"| {d} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("study", choices=["kick", "t5"])
    args = parser.parse_args(argv)
    sys.stdout.reconfigure(encoding="utf-8")
    check_freeze()
    text = f"commit {git_state()}\n\n" + (kick_sweep() if args.study == "kick" else t5_sweep())
    print(text)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / f"{args.study}.md").write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
