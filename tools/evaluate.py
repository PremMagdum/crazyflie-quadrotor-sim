"""Step 7: run the evaluation suite E1-E4 once per controller and score it against the
pre-registered pass criteria (results.md A3, measured as Amendment 3 says).

    python -m tools.evaluate --evaluation                     # both controllers, E1-E4
    python -m tools.evaluate --evaluation --out outputs/evaluation/table.md
    python -m tools.evaluate --evaluation --animation         # also write the GIFs (slow)

--evaluation is required: these scenarios are never tuned against, so a run is a deliberate
act. Before anything runs, the frozen controller files are checked against results.md D0
(tools/freeze.py); a changed file stops the run.

Outputs, under outputs/evaluation/:
    <controller>/<scenario>/   plots and run.npz of each run (as tools.run_scenario writes)
    summary.json               every number, with the date, git commit and freeze check
and a markdown comparison table printed (and written to --out if given), ready for
results.md Part D.

The metrics are in quadsim/metrics.py. This file only runs the scenarios, applies the
A3 limits and prints the table. E5, the Monte Carlo, is tools/monte_carlo.py.
"""

import argparse
import datetime
import json
import math
import sys
from pathlib import Path

import numpy as np

from quadsim.metrics import gust_metrics, step_metrics, tracking_error
from quadsim.params import load_vehicle
from quadsim.scenarios import load_scenario
from tools.freeze import check_freeze, git_state
from tools.run_scenario import POSITION_TARGETS, ATTITUDE_TARGETS, run

SCENARIOS = ("E1", "E2", "E3a", "E3b", "E4")
CONTROLLERS = ("pid", "lqr")
DEFAULT_OUTPUT = Path("outputs") / "evaluation"

# results.md A3 limits used in E1-E4 (the step rows come from tools/run_scenario.py).
TRACKING_RMS_MAX = 0.10      # [m] E1, E2
TRACKING_MAX_MAX = 0.25      # [m] E1, E2
GUST_PEAK_MAX = 0.2          # [m] E3a, E3b
GUST_RECOVERY_MAX = 3.0      # [s] E3a
SATURATION_MAX = 5.0         # [% of run] E1-E4


def saturated_pct(commands, params) -> float:
    """Percentage of the run with any rotor command at omega_min or omega_max (Amendment 3,
    item 7). commands has one row per physics step, each control command held for exactly
    two rows, so this equals the percentage of control steps."""
    at_limit = np.any((commands <= params.omega_min) | (commands >= params.omega_max), axis=1)
    return float(100.0 * np.mean(at_limit))


def row(metric, value, unit, limit, scale=1.0):
    """One scored metric. value and limit in SI; scale converts both for display (100 for
    m -> cm). pass is value <= limit, so NaN (e.g. never settles) fails."""
    value = float(value)
    return {"metric": metric, "value": value * scale, "unit": unit, "limit": limit * scale,
            "pass": bool(value <= limit)}


def score(scenario, times, states, commands, refs, params) -> list:
    """The A3 rows that apply to one evaluation scenario, as a list of row() dicts."""
    name = scenario.name
    rows = []
    if name in ("E1", "E2"):
        te = tracking_error(states, refs)
        rows.append(row("RMS tracking error", te["rms"], "m", TRACKING_RMS_MAX))
        rows.append(row("max tracking error", te["max"], "m", TRACKING_MAX_MAX))
    elif name in ("E3a", "E3b"):
        onset = float(scenario.wind["start"]) if scenario.wind["kind"] == "step" else 0.0
        gm = gust_metrics(times, states, refs, onset=onset)
        rows.append(row("peak position deviation", gm["peak_deviation"], "m", GUST_PEAK_MAX))
        if scenario.wind["kind"] == "step":
            rows.append(row("recovery time to 5 cm", gm["recovery_time"], "s",
                            GUST_RECOVERY_MAX))
    elif name == "E4":
        rows.extend(e4_rows(scenario, times, states))
    else:
        raise ValueError(f"{name} is not one of {SCENARIOS}")
    rows.append(row("time any rotor saturated", saturated_pct(commands, params), "%",
                    SATURATION_MAX))
    return rows


def e4_rows(scenario, times, states) -> list:
    """E4 (Amendment 3, item 6): step metrics from the step time on; x and z against the A3
    position row, yaw against the attitude rows."""
    step = scenario.steps[0]
    after = times >= step["at"] - 1e-12
    t = times[after]
    rows = []
    for i, axis in ((0, "x"), (2, "z")):
        y0, r = scenario.start_position[i], float(step["position"][i])
        m = step_metrics(t, states[after, i], y0=y0, r=r)
        rows.append(row(f"{axis} settling time", m["settling_time"], "s",
                        POSITION_TARGETS["settling_time"]))
        rows.append(row(f"{axis} overshoot", m["overshoot_pct"], "%",
                        POSITION_TARGETS["overshoot_pct"]))
        rows.append(row(f"{axis} steady-state error", m["ss_error"], "cm",
                        POSITION_TARGETS["ss_error"], scale=100.0))
    m = step_metrics(t, states[after, 8], y0=scenario.start_attitude[2],
                     r=math.radians(step["yaw_deg"]))
    rows.append(row("yaw settling time", m["settling_time"], "s",
                    ATTITUDE_TARGETS["settling_time"]))
    rows.append(row("yaw overshoot", m["overshoot_pct"], "%", ATTITUDE_TARGETS["overshoot_pct"]))
    return rows


def evaluate_controller(controller, output_dir=DEFAULT_OUTPUT, animation=False,
                        scenarios=SCENARIOS) -> dict:
    """Run each scenario once with one controller; {scenario: rows}. Saves the plots."""
    params = load_vehicle()
    results = {}
    for name in scenarios:
        scenario = load_scenario(name)
        times, states, commands, refs = run(name, controller=controller, evaluation=True,
                                            animation=animation,
                                            output_dir=Path(output_dir) / controller)
        results[name] = score(scenario, times, states, commands, refs, params)
    return results


def fmt(value):
    return "never" if math.isnan(value) else f"{value:.3g}" if abs(value) < 1e3 else f"{value:.0f}"


def comparison_table(results: dict) -> str:
    """Markdown table: one line per scenario and A3 row, one value/pass column per controller.
    results = {controller: {scenario: rows}}."""
    controllers = list(results)
    head = "| Scenario | Metric | Limit | " + " | ".join(c.upper() for c in controllers) + " |"
    lines = [head, "|" + "---|" * (3 + len(controllers))]
    first = results[controllers[0]]
    for name, rows in first.items():
        for k, r in enumerate(rows):
            cells = []
            for c in controllers:
                rc = results[c][name][k]
                cells.append(f"{fmt(rc['value'])} {rc['unit']} {'✓' if rc['pass'] else '✗'}")
            lines.append(f"| {name} | {r['metric']} | ≤ {r['limit']:g} {r['unit']} | "
                         + " | ".join(cells) + " |")
    lines.append("| **all rows** | | | " + " | ".join(
        f"**{sum(all(x['pass'] for x in rows) for rows in results[c].values())} of "
        f"{len(results[c])} scenarios pass**" for c in controllers) + " |")
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--evaluation", action="store_true",
                        help="required: confirms this is the one evaluation run")
    parser.add_argument("--controllers", nargs="+", choices=CONTROLLERS, default=CONTROLLERS)
    parser.add_argument("--animation", action="store_true", help="also write the GIFs")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--out", type=Path, help="also write the markdown table here")
    args = parser.parse_args(argv)
    if not args.evaluation:
        parser.error("the evaluation suite is never tuned against (results.md A2); pass "
                     "--evaluation to confirm this is the evaluation run")

    check_freeze()
    state = git_state()
    results = {c: evaluate_controller(c, args.output, args.animation) for c in args.controllers}
    table = comparison_table(results)
    header = (f"Evaluation E1-E4, run {datetime.date.today().isoformat()}, commit {state}; "
              "frozen files match results.md D0. Command: python -m tools.evaluate "
              + " ".join(argv if argv is not None else sys.argv[1:]))
    print()
    print(header)
    print()
    print(table)
    args.output.mkdir(parents=True, exist_ok=True)
    with open(args.output / "summary.json", "w", encoding="utf-8") as f:
        json.dump({"header": header, "results": results}, f, indent=2)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(header + "\n\n" + table + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
