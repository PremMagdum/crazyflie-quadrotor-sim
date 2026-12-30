"""Step 9: the README's figures, drawn from the SAVED step 7 runs (no simulation is run here).

    python -m tools.readme_figures            # writes docs/figures/

Needs outputs/evaluation/ and outputs/monte_carlo/ (results.md D1, D2),
outputs/margins/bode.png (D4) and outputs/delay/kick.md (F1). Those folders are not in git; the figures are.

    evaluation.png   E1 tracking in x, E3a step gust in x, Monte Carlo final position errors
    bode.png         copy of the margin tool's Bode plot
    e1_lqr.gif       E1 waypoint square flown by the LQR, played at twice real time
    comparison.gif   E1 and E2 seen from above, both controllers together, twice real time
    delay.png        F1 delay sweep: remaining angle against delay, with the F0 predictions
"""

import csv
import shutil
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

from quadsim.params import load_vehicle  # noqa: E402
from tools.animate import animate  # noqa: E402
from tools.margins import GRID, LQR_COLOUR, PID_COLOUR, TEXT, TEXT_2  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT / "outputs" / "evaluation"
MONTE_CARLO = ROOT / "outputs" / "monte_carlo"
BODE = ROOT / "outputs" / "margins" / "bode.png"
DELAY = ROOT / "outputs" / "delay" / "kick.md"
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


def comparison_animation(path, fps=12, speed=2.0):
    """Top view of E1 and E2: the path, the setpoint, and both vehicles with their trails."""
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.6), layout="constrained")
    panels = (("E1", "Waypoint square, 0.5 m/s"), ("E2", "Figure-8, 10 s per lap"))
    drawn = []                                     # (positions, trail, marker) for each vehicle
    setpoints = []                                 # (positions, marker) for each panel
    for ax, (scenario, title) in zip(axes, panels):
        for name, label, colour in CONTROLLERS:
            run = np.load(RUNS / name / scenario / "run.npz")
            times, xy = run["times"], run["states"][:, 0:2]
            (trail,) = ax.plot([], [], color=colour, lw=2, alpha=0.7)
            (marker,) = ax.plot([], [], "o", color=colour, ms=10, label=label, zorder=3)
            drawn.append((xy, trail, marker))
        refs = run["refs"][:, 0:2]
        ax.plot(refs[:, 0], refs[:, 1], color=TEXT, lw=1, ls="--", zorder=1)
        (cross,) = ax.plot([], [], "x", color=TEXT, ms=9, mew=2, label="setpoint", zorder=4)
        setpoints.append((refs, cross))
        ax.set(title=title, xlabel="x [m]", ylabel="y [m]")
        ax.grid(color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
    axes[0].set(xlim=(-0.35, 1.35), ylim=(-0.35, 1.35), aspect="equal")
    axes[1].set(xlim=(-1.35, 1.35), ylim=(-1.35, 1.35), aspect="equal")
    axes[1].legend(frameon=False, loc="upper right", ncols=3, fontsize=9)
    clock = fig.suptitle("t = 0.0 s", fontsize=11)

    dt = times[1] - times[0]
    stride = round(speed / (fps * dt))             # physics steps per GIF frame
    longest = max(len(xy) for xy, _, _ in drawn)

    def draw(k):
        for xy, trail, marker in drawn:            # E1 is 2 s shorter: hold its last position
            i = min(k, len(xy) - 1)
            trail.set_data(xy[: i + 1: 20, 0], xy[: i + 1: 20, 1])
            marker.set_data([xy[i, 0]], [xy[i, 1]])
        for refs, cross in setpoints:
            i = min(k, len(refs) - 1)
            cross.set_data([refs[i, 0]], [refs[i, 1]])
        clock.set_text(f"t = {k * dt:.1f} s  (played at {speed:.0f}× speed)")

    anim = FuncAnimation(fig, draw, frames=range(0, longest, stride), blit=False)
    anim.save(path, writer=PillowWriter(fps=fps), dpi=90)
    plt.close(fig)


def delay_figure(path):
    """F1: largest angle left 18-20 s after a 1 degree kick, for each delay."""
    rows = []
    for line in DELAY.read_text(encoding="utf-8").splitlines():
        cells = [cell.strip() for cell in line.strip().strip("|").split("|")]
        if cells[0].isdigit():                     # delay | PID early / late | ok | LQR ... | ok
            rows.append((float(cells[0]), float(cells[1].split("/")[1]),
                         float(cells[3].split("/")[1])))
    delay, pid, lqr = np.array(rows).T
    fig, ax = plt.subplots(figsize=(9, 4), layout="constrained")
    # The F0 predictions and F1 simulated critical delays, as logged in results.md
    for angle, label, colour, predicted, simulated in (
            (pid, "PID", PID_COLOUR, 35.6, 34.5), (lqr, "LQR", LQR_COLOUR, 14.0, 24.5)):
        ax.semilogy(delay, angle, color=colour, lw=2, marker="o", ms=3,
                    label=f"{label}, lost stability at {simulated} ms")
        ax.axvline(predicted, color=colour, lw=1.5, ls="--",
                   label=f"{label}, predicted {predicted:.1f} ms")
    ax.axhline(1.0, color=TEXT_2, lw=1, ls=":", label="size of the kick")
    ax.set(xlim=(0, 45), ylim=(1e-13, 1e6), xlabel="delay between controller and motors [ms]",
           ylabel="largest angle after 18–20 s [deg]",
           title="Recovery from a 1° kick at hover")
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False, fontsize=9, loc="center left")
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    evaluation_figure(OUT / "evaluation.png")
    shutil.copyfile(BODE, OUT / "bode.png")
    run = np.load(RUNS / "lqr" / "E1" / "run.npz")
    animate(run["times"], run["states"], OUT / "e1_lqr.gif", refs=run["refs"],
            params=load_vehicle(), title="E1 waypoint square [LQR], 2x speed", fps=12, speed=2.0)
    comparison_animation(OUT / "comparison.gif")
    delay_figure(OUT / "delay.png")
    for path in sorted(OUT.iterdir()):
        print(f"{path.relative_to(ROOT)}  {path.stat().st_size / 1000:.0f} kB")


if __name__ == "__main__":
    main()
