"""Step 5f and step 6 sweeps: run the pre-registered grids and print markdown tables.

    python -m tools.step5_sweep first_look          # PID, one effect at a time (42 runs)
    python -m tools.step5_sweep gate                # PID, all effects at once, seeds 1-10 (50 runs)
    python -m tools.step5_sweep gate --gains FILE   # with other PID gains (retuning)
    python -m tools.step5_sweep first_look --out outputs/first_look.md

    python -m tools.step5_sweep first_look --controller lqr   # LQR, T3-T5 only (34 runs)
    python -m tools.step5_sweep gate --controller lqr         # LQR, T3-T5, seeds 1-10 (30 runs)
    python -m tools.step5_sweep gate --controller lqr --weights FILE

PID grids: results.md C5. LQR grids: results.md C6 (step 6 gate pre-registration): the same
cases without T1/T2 (Amendment 2). The LQR always holds position, so every LQR run is judged by
the position-mode rule; on T3 (yaw step) it must also have every angle within 15 deg of its
setpoint over the last 1 s (the attitude-mode condition), so the yaw step is checked too.

Each row is one run of the cascaded PID on a tuning scenario. The columns are:
    stable          the pre-registered rule (quadsim.metrics.stability_check)
    max tilt        largest tilt over the run [deg]
    min z           lowest height [m] (not used by the rule in attitude mode)
    final pos err   largest 3D position error over the last 1 s [m]
    final ang err   largest angle error over the last 1 s [deg]
    step metrics    for each stepped axis: 2 % settling [s] / overshoot [%] / ss error, with
                    "ok" if it meets every results.md A3 row for that axis, else "miss"
    sat             time any rotor command is at a limit [% of run]
The step metrics are reported next to the gate; they are not part of it.

Nothing here is tuned: the grids are fixed in results.md C5 before any run.
"""

import argparse
import datetime
import subprocess
import sys
from pathlib import Path

import numpy as np

from quadsim.gains import DEFAULT_GAINS_FILE
from quadsim.lqr_weights import DEFAULT_WEIGHTS_FILE
from quadsim.metrics import FINAL_ANGLE_LIMIT, stability_check
from quadsim.params import load_vehicle
from quadsim.scenarios import load_scenario
from tools.run_scenario import (ALTITUDE_TARGETS, ATTITUDE_TARGETS, POSITION_TARGETS,
                                attitude_step_report, position_step_report, run)

ATTITUDE = ["T1", "T2", "T3"]
POSITION = ["T4", "T5"]
MISMATCH_CORNERS = ["mass=0.8", "mass=1.2", "inertia=0.8", "inertia=1.2", "k_thrust=0.9",
                    "k_thrust=1.1", "motor_time_constant=1.3"]


def scenarios_for(controller):
    """The tuning scenarios a controller is run on: all of T1-T5 for the PID; T3-T5 for the
    LQR (results.md A5 Amendment 2)."""
    return ATTITUDE + POSITION if controller == "pid" else ["T3"] + POSITION


def first_look_cases(controller="pid"):
    """results.md C5 (PID) / C6 (LQR), first look: one effect at a time; everything else off.
    Each case is (group, scenario name, keyword overrides for run())."""
    scenarios = scenarios_for(controller)
    cases = [("baseline", s, {}) for s in scenarios]
    cases += [("noise", s, {"effects": "all", "seed": k})
              for s in scenarios for k in (1, 2, 3)]
    cases += [("step gust", s, {"wind": "step"}) for s in POSITION]
    cases += [("random gust", s, {"wind": "random", "seed": k})
              for s in POSITION for k in (1, 2, 3)]
    cases += [("mismatch", s, {"mismatch": m}) for s in POSITION for m in MISMATCH_CORNERS]
    return cases


def gate_cases(controller="pid"):
    """results.md C5 (PID: T1-T5) / C6 (LQR: T3-T5), gate: noise + random gusts + random
    mismatch, seeds 1-10."""
    return [("all effects", s, {"effects": "all", "wind": "random", "mismatch": "random",
                                "seed": k})
            for s in scenarios_for(controller) for k in range(1, 11)]


GRIDS = {"first_look": first_look_cases, "gate": gate_cases}


def settings_text(overrides):
    """Short label for a case's overrides, e.g. 'noise, wind random, mismatch random, seed 3'."""
    parts = []
    if overrides.get("effects") == "all":
        parts.append("noise")
    if "wind" in overrides:
        parts.append(f"wind {overrides['wind']}")
    if "mismatch" in overrides:
        parts.append(f"mismatch {overrides['mismatch']}")
    if "seed" in overrides:
        parts.append(f"seed {overrides['seed']}")
    return ", ".join(parts) or "none"


def step_text(scenario, times, states, commands, params):
    """The step metrics of every stepped axis, as one short string, and the saturation %."""
    pieces, sat = [], 0.0
    if scenario.mode == "attitude":
        for row in attitude_step_report(scenario, times, states, commands, params):
            m, sat = row["metrics"], row["saturated_pct"]
            ok = (m["settling_time"] <= ATTITUDE_TARGETS["settling_time"]
                  and m["overshoot_pct"] <= ATTITUDE_TARGETS["overshoot_pct"])
            pieces.append(f"{row['angle']}: {m['settling_time']:.3f} s / "
                          f"{m['overshoot_pct']:.2f} % / {np.degrees(m['ss_error']):.3f}° "
                          f"{'ok' if ok else 'miss'}")
    else:
        for row in position_step_report(scenario, times, states, commands, params):
            m, sat = row["metrics"], row["saturated_pct"]
            target = ALTITUDE_TARGETS if row["axis"] == "z" else POSITION_TARGETS
            ok = (m["settling_time"] <= target["settling_time"]
                  and m["overshoot_pct"] <= target["overshoot_pct"]
                  and m["ss_error"] <= target["ss_error"])
            pieces.append(f"{row['axis']}: {m['settling_time']:.3f} s / "
                          f"{m['overshoot_pct']:.2f} % / {100 * m['ss_error']:.2f} cm "
                          f"{'ok' if ok else 'miss'}")
    return "; ".join(pieces), sat


def lqr_stable(check_position, check_attitude, scenario):
    """The step 6 rule (results.md C6) from the stability_check results: the position-mode
    rule, and on attitude-mode scenarios (T3) also every angle error <= 15 deg over the last 1 s."""
    stable = bool(check_position["stable"])
    if scenario.mode == "attitude":
        stable = stable and bool(check_attitude["final_angle_error"] <= FINAL_ANGLE_LIMIT)
    return stable


def run_case(group, name, overrides, gains_path=DEFAULT_GAINS_FILE, controller="pid",
             weights_path=DEFAULT_WEIGHTS_FILE):
    """Run one case and return its table row as a dict."""
    params = load_vehicle()
    scenario = load_scenario(name)
    times, states, commands, refs = run(name, controller=controller, animation=False,
                                        save=False, gains_path=gains_path,
                                        weights_path=weights_path, **overrides)
    if controller == "pid":
        check = stability_check(times, states, refs, scenario.mode)
    else:
        check = stability_check(times, states, refs, "position")
        check_att = stability_check(times, states, refs, "attitude")
        check = {**check, "final_angle_error": check_att["final_angle_error"],
                 "stable": lqr_stable(check, check_att, scenario)}
    steps, sat = step_text(scenario, times, states, commands, params)
    return {"group": group, "scenario": name, "settings": settings_text(overrides),
            "stable": bool(check["stable"]),
            "max_tilt_deg": float(np.degrees(check["max_tilt"])),
            "min_z": float(check["min_z"]),
            "final_position_error": float(check["final_position_error"]),
            "final_angle_error_deg": float(np.degrees(check["final_angle_error"])),
            "steps": steps, "saturated_pct": float(sat)}


def markdown_table(rows):
    lines = ["| Group | Scenario | Settings | Stable | Max tilt | Min z | Final pos err | "
             "Final ang err | Step metrics (settling / overshoot / ss error) | Sat |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['group']} | {r['scenario']} | {r['settings']} | "
                     f"{'yes' if r['stable'] else '**NO**'} | {r['max_tilt_deg']:.2f}° | "
                     f"{r['min_z']:.3f} m | {r['final_position_error']:.3f} m | "
                     f"{r['final_angle_error_deg']:.2f}° | {r['steps']} | "
                     f"{r['saturated_pct']:.1f} % |")
    return "\n".join(lines)


def header(grid, gains_path, rows, controller="pid", weights_path=DEFAULT_WEIGHTS_FILE):
    try:
        commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True,
                                text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        commit = "unknown"
    n_stable = sum(r["stable"] for r in rows)
    if controller == "pid":
        return (f"Step 5f sweep `{grid}`, {datetime.date.today().isoformat()}, commit {commit}, "
                f"gains `{gains_path}`: {n_stable} of {len(rows)} runs stable.")
    return (f"Step 6 LQR sweep `{grid}`, {datetime.date.today().isoformat()}, commit {commit}, "
            f"weights `{weights_path}`: {n_stable} of {len(rows)} runs stable.")


def sweep(grid, gains_path=DEFAULT_GAINS_FILE, progress=True, controller="pid",
          weights_path=DEFAULT_WEIGHTS_FILE):
    rows = []
    cases = GRIDS[grid](controller)
    for i, (group, name, overrides) in enumerate(cases, start=1):
        if progress:
            print(f"[{i}/{len(cases)}] {name} {settings_text(overrides)}", file=sys.stderr)
        rows.append(run_case(group, name, overrides, gains_path, controller, weights_path))
    return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description="Run a step 5f grid and print a table.")
    parser.add_argument("grid", choices=sorted(GRIDS))
    parser.add_argument("--controller", default="pid", choices=["pid", "lqr"])
    parser.add_argument("--gains", default=str(DEFAULT_GAINS_FILE), help="PID gains file")
    parser.add_argument("--weights", default=str(DEFAULT_WEIGHTS_FILE), help="LQR weights file")
    parser.add_argument("--out", help="also write the table to this file")
    args = parser.parse_args(argv)

    rows = sweep(args.grid, args.gains, controller=args.controller, weights_path=args.weights)
    text = (header(args.grid, args.gains, rows, args.controller, args.weights) + "\n\n"
            + markdown_table(rows) + "\n")
    print(text)
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
