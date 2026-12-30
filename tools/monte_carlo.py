"""Step 7: the E5 Monte Carlo (results.md A4 and Amendment 3, item 8).

    python -m tools.monte_carlo --evaluation                  # 300 runs x both controllers
    python -m tools.monte_carlo --evaluation --workers 8      # in 8 processes (default: up to 8)
    python -m tools.monte_carlo --evaluation --out outputs/monte_carlo/table.md

Run i (i = 0...299) uses seed 1000 + i, the same for both controllers. One seed fixes every
random draw of that run, each from its own child of np.random.SeedSequence(seed):
    child 0  wind (random gusts, A0)                 - tools/run_scenario.make_disturbances
    child 1  sensor noise                            - tools/run_scenario.make_disturbances
    child 2  parameter mismatch (A4)                 - tools/run_scenario.random_plant
    child 3  initial offset (this file):  position offsets x, y, z drawn first, each
             uniform in [-0.5, 0.5] m, then roll, pitch, yaw, each uniform in [-10, 10] deg
So the plant, gusts and noise of seed 1000 are the same for the PID and the LQR.

Each run: the vehicle starts at rest at hover (0, 0, 1) m plus the offset, with its rotors at
the mismatched plant's own hover trim; the setpoint is hover until t = 3 s, then the E4
command, (1, 0, 2) m and yaw 45 deg (config/scenarios.yaml, monte_carlo: E5). The
controller is built from the NOMINAL parameters, with its integrators at zero. Success is
quadsim.metrics.mc_success; the rate's uncertainty is quadsim.metrics.wilson_interval.
A run that raises an error, or whose states blow up to NaN, is a failure and is still logged.

Outputs, under outputs/monte_carlo/:
    runs_<controller>.csv   one line per run: seed, draws, success and the numbers behind it
    summary.json            the summary of each controller, date, commit and freeze check
and a markdown summary printed (and written to --out if given), for results.md Part D.
"""

import argparse
import csv
import datetime
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from quadsim.metrics import mc_success, wilson_interval
from quadsim.params import load_vehicle
from quadsim.scenarios import load_scenario
from quadsim.sim import simulate
from tools.evaluate import saturated_pct
from tools.freeze import check_freeze, git_state
from tools.run_scenario import (DT_CONTROL, DT_PHYSICS, DEFAULT_GAINS_FILE, DEFAULT_WEIGHTS_FILE,
                                make_controller, make_disturbances, random_plant)

N_RUNS = 300                               # results.md A4
FIRST_SEED = 1000                          # run i uses seed FIRST_SEED + i
SEEDS = tuple(range(FIRST_SEED, FIRST_SEED + N_RUNS))
POSITION_OFFSET_MAX = 0.5                  # [m] per axis, A4
ANGLE_OFFSET_MAX_DEG = 10.0                # [deg] roll, pitch, yaw each, A4
TARGET = np.array([1.0, 0.0, 2.0])         # [m] the E4 command, A4
CONTROLLERS = ("pid", "lqr")
DEFAULT_OUTPUT = Path("outputs") / "monte_carlo"


def initial_offset(seed):
    """The A4 initial offset for one seed: (position offset (3,) [m], angles (3,) [rad])."""
    rng = np.random.default_rng(np.random.SeedSequence(seed).spawn(4)[3])
    position = rng.uniform(-POSITION_OFFSET_MAX, POSITION_OFFSET_MAX, 3)
    angles = np.radians(rng.uniform(-ANGLE_OFFSET_MAX_DEG, ANGLE_OFFSET_MAX_DEG, 3))
    return position, angles


def initial_state(scenario, plant, seed):
    """Plant state (16,) at t = 0: at rest at the start position plus the offset, at the
    offset attitude, rotors at the plant's hover trim."""
    position, angles = initial_offset(seed)
    x0 = scenario.initial_state(plant)
    x0[0:3] += position
    x0[6:9] = angles
    return x0


def one_run(controller, seed, duration=None, gains_path=DEFAULT_GAINS_FILE,
            weights_path=DEFAULT_WEIGHTS_FILE) -> dict:
    """One Monte Carlo run; returns its CSV line as a dict.

    duration: None for the A4 10 s; a shorter value only for the tests.
    """
    scenario = load_scenario("E5")
    if duration is not None:
        scenario = replace(scenario, duration=float(duration))
    params = load_vehicle()
    plant, factors = random_plant(params, seed)
    position, angles = initial_offset(seed)
    line = {"seed": seed, "controller": controller,
            "dx": position[0], "dy": position[1], "dz": position[2],
            "roll0_deg": math.degrees(angles[0]), "pitch0_deg": math.degrees(angles[1]),
            "yaw0_deg": math.degrees(angles[2]),
            "mass": factors["mass"], "Ixx": factors["inertia"][0],
            "Iyy": factors["inertia"][1], "Izz": factors["inertia"][2],
            "k_T": factors["k_thrust"], "k_Q": factors["k_torque"],
            "tau": factors["motor_time_constant"]}

    n = round(scenario.duration / DT_PHYSICS)
    wind, sensor, _ = make_disturbances(scenario, n, DT_PHYSICS, seed=seed)
    x0 = initial_state(scenario, plant, seed)
    ctrl = make_controller(controller, scenario, params, gains_path, weights_path)
    try:
        with np.errstate(all="ignore"):      # a diverging run may overflow; judged below
            times, states, commands = simulate(x0, ctrl, plant, scenario.duration,
                                               dt_physics=DT_PHYSICS, dt_control=DT_CONTROL,
                                               wind=wind, sensor=sensor)
    except Exception as err:                 # Amendment 3: an error is a failure, not a crash
        return {**line, "success": False, "final_position_error": math.nan,
                "max_tilt_deg": math.nan, "min_z": math.nan, "saturated_pct": math.nan,
                "error": f"{type(err).__name__}: {err}"}
    with np.errstate(invalid="ignore"):
        result = mc_success(times, states, TARGET)
    return {**line, "success": bool(result["success"]),
            "final_position_error": float(result["final_position_error"]),
            "max_tilt_deg": math.degrees(result["max_tilt"]), "min_z": float(result["min_z"]),
            "saturated_pct": saturated_pct(commands, params), "error": ""}


def _one_run_args(args):
    return one_run(*args)


def run_all(controller, seeds=SEEDS, workers=1, duration=None) -> list:
    """Every run for one controller, in seed order (the order does not depend on workers)."""
    jobs = [(controller, seed, duration) for seed in seeds]
    if workers <= 1:
        return [one_run(*job) for job in jobs]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(_one_run_args, jobs))


def summarise(lines) -> dict:
    """Success count, rate, 95 % Wilson interval, and the rule-of-three bound if no run failed
    (results.md A4)."""
    n = len(lines)
    k = sum(1 for line in lines if line["success"])
    low, high = wilson_interval(k, n)
    failed = [line["seed"] for line in lines if not line["success"]]
    return {"runs": n, "successes": k, "rate": k / n, "wilson_low": float(low),
            "wilson_high": float(high),
            "rule_of_three_failure_rate_max": (3.0 / n) if k == n else None,
            "failed_seeds": failed,
            "errors": sum(1 for line in lines if line["error"]),
            "pass": k / n >= 0.95}


def paired_counts(lines_a, lines_b) -> dict:
    """With the same seeds for both controllers: how many seeds each one alone fails.
    Descriptive only (no test was pre-registered)."""
    a = {line["seed"]: line["success"] for line in lines_a}
    b = {line["seed"]: line["success"] for line in lines_b}
    seeds = sorted(a.keys() & b.keys())
    return {"both succeed": sum(a[s] and b[s] for s in seeds),
            "only first succeeds": sum(a[s] and not b[s] for s in seeds),
            "only second succeeds": sum(b[s] and not a[s] for s in seeds),
            "both fail": sum(not a[s] and not b[s] for s in seeds)}


def summary_table(summaries: dict) -> str:
    """Markdown table, one line per controller."""
    lines = ["| Controller | Successes | Rate | 95 % Wilson interval | Pass (≥ 95 %) | "
             "Errors | Failed seeds |", "|---|---|---|---|---|---|---|"]
    for c, s in summaries.items():
        failed = ", ".join(str(x) for x in s["failed_seeds"][:20])
        if len(s["failed_seeds"]) > 20:
            failed += f", … ({len(s['failed_seeds'])} in all)"
        lines.append(f"| {c.upper()} | {s['successes']} / {s['runs']} | {100 * s['rate']:.1f} % | "
                     f"{100 * s['wilson_low']:.1f}–{100 * s['wilson_high']:.1f} % | "
                     f"{'✓' if s['pass'] else '✗'} | {s['errors']} | {failed or 'none'} |")
    for c, s in summaries.items():
        if s["rule_of_three_failure_rate_max"] is not None:
            lines.append(f"\n{c.upper()}: no failures; rule of three: failure rate < "
                         f"{100 * s['rule_of_three_failure_rate_max']:.1f} % at 95 %.")
    return "\n".join(lines)


def write_csv(path, lines) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(lines[0]))
        writer.writeheader()
        writer.writerows(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--evaluation", action="store_true",
                        help="required: confirms this is the one evaluation run")
    parser.add_argument("--controllers", nargs="+", choices=CONTROLLERS, default=CONTROLLERS)
    parser.add_argument("--workers", type=int, default=min(8, os.cpu_count() or 1))
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--out", type=Path, help="also write the markdown summary here")
    args = parser.parse_args(argv)
    if not args.evaluation:
        parser.error("E5 is in the evaluation suite, never tuned against (results.md A2); "
                     "pass --evaluation to confirm this is the evaluation run")

    check_freeze()
    state = git_state()
    all_lines, summaries = {}, {}
    for c in args.controllers:
        print(f"{c}: {N_RUNS} runs on {args.workers} worker(s)...", flush=True)
        all_lines[c] = run_all(c, workers=args.workers)
        write_csv(args.output / f"runs_{c}.csv", all_lines[c])
        summaries[c] = summarise(all_lines[c])

    text = summary_table(summaries)
    if len(args.controllers) == 2:
        p = paired_counts(all_lines["pid"], all_lines["lqr"])
        text += ("\n\nSame seeds, paired (descriptive): both succeed "
                 f"{p['both succeed']}, only PID {p['only first succeeds']}, "
                 f"only LQR {p['only second succeeds']}, both fail {p['both fail']}.")
    header = (f"Monte Carlo E5, run {datetime.date.today().isoformat()}, commit {state}; "
              f"frozen files match results.md D0; seeds {SEEDS[0]}-{SEEDS[-1]}. Command: "
              "python -m tools.monte_carlo " + " ".join(argv if argv is not None else sys.argv[1:]))
    print()
    print(header)
    print()
    print(text)
    args.output.mkdir(parents=True, exist_ok=True)
    with open(args.output / "summary.json", "w", encoding="utf-8") as f:
        json.dump({"header": header, "summaries": summaries}, f, indent=2)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(header + "\n\n" + text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
