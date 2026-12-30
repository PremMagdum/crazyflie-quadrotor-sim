"""Step 9: the README's figures, drawn from the SAVED step 7 runs (no simulation is run here).

    python -m tools.readme_figures            # writes docs/figures/

Needs outputs/evaluation/ and outputs/monte_carlo/ (results.md D1, D2) and
outputs/margins/bode.png (D4). Those folders are not in git; the figures are.

    evaluation.png   E1 tracking in x, E3a step gust in x, Monte Carlo final position errors
    bode.png         copy of the margin tool's Bode plot
    e1_lqr.gif       E1 waypoint square flown by the LQR, played at twice real time
"""

import csv
import shutil
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from quadsim.params import load_vehicle  # noqa: E402
from tools.animate import animate  # noqa: E402
from tools.margins import GRID, LQR_COLOUR, PID_COLOUR, TEXT, TEXT_2  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT / "outputs" / "evaluation"
MONTE_CARLO = ROOT / "outputs" / "monte_carlo"
BODE = ROOT / "outputs" / "margins" / "bode.png"
OUT = ROOT / "docs" / "figures"
CONTROLLERS = (("pid", "PID", PID_COLOUR), ("lqr", "LQR", LQR_COLOUR))
SUCCESS_LIMIT = 0.1                     # [m] results.md A4: final position error


def final_errors(controller):
    """Sorted final position errors [m] of the 300 Monte Carlo runs."""
    with open(MONTE_CARLO / f"runs_{controller}.csv", newline="", encoding="utf-8") as f:
        return np.sort([float(line["final_position_error"]) for line in csv.DictReader(f)])


def evaluation_figure(path):
    fig, (square, gust, monte) = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")
    for name, label, colour in CONTROLLERS:
        run = np.load(RUNS / name / "E1" / "run.npz")
        square.plot(run["times"], run["states"][:, 0], color=colour, lw=2, label=label)
        refs = run["refs"]
        times = run["times"]

        run = np.load(RUNS / name / "E3a" / "run.npz")
        gust.plot(run["times"], 100 * run["states"][:, 0], color=colour, lw=2, label=label)

        errors = 100 * final_errors(name)
        share = 100 * np.arange(1, len(errors) + 1) / len(errors)
        monte.plot(errors, share, color=colour, lw=2, label=label)
    square.plot(times, refs[:, 0], color=TEXT, lw=1, ls="--", label="setpoint")
    gust.axvline(2.0, color=TEXT_2, lw=1, ls=":", label="gust starts")
    monte.axvline(100 * SUCCESS_LIMIT, color=TEXT_2, lw=1, ls=":", label="success limit")

    square.set(title="E1: waypoint square at 0.5 m/s", xlabel="time [s]", ylabel="x [m]")
    gust.set(title="E3a: 2 m/s step gust in x", xlabel="time [s]", ylabel="x deviation [cm]")
    monte.set(title="E5: 300 Monte Carlo runs each", xlabel="final position error [cm]",
              ylabel="runs at or below this error [%]", ylim=(0, 102))
    for ax in (square, gust, monte):
        ax.grid(color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(frameon=False, fontsize=9)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    evaluation_figure(OUT / "evaluation.png")
    shutil.copyfile(BODE, OUT / "bode.png")
    run = np.load(RUNS / "lqr" / "E1" / "run.npz")
    animate(run["times"], run["states"], OUT / "e1_lqr.gif", refs=run["refs"],
            params=load_vehicle(), title="E1 waypoint square [LQR], 2x speed", fps=12, speed=2.0)
    for path in sorted(OUT.iterdir()):
        print(f"{path.relative_to(ROOT)}  {path.stat().st_size / 1000:.0f} kB")


if __name__ == "__main__":
    main()
