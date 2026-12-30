"""Standard plots of a simulation run.

    from tools.plots import plot_states
    plot_states(times, states, "Free fall", "outputs/free_fall.png")

The standard set for a scenario run (tools/run_scenario.py) is plot_states (the 12
rigid-body states), plot_tracking (reference vs actual) and plot_rotors (command vs speed).
"""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # draw to files without opening a window (works in tests and scripts)
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def plot_states(times, states, title, path):
    """Plot the 12 states against time in four panels and save as an image.

    Args:
        times:  shape (n,) [s]
        states: shape (n, 12), rows in state order [x..z, vx..vz, phi, theta, psi, p, q, r]
        title:  figure title
        path:   where to save, e.g. "outputs/run.png" (folders are created if needed)
    """
    fig, axes = plt.subplots(4, 1, figsize=(8, 10), sharex=True)
    panels = [
        (slice(0, 3), ["x", "y", "z"], "position [m]", 1.0),
        (slice(3, 6), ["vx", "vy", "vz"], "velocity [m/s]", 1.0),
        (slice(6, 9), ["roll φ", "pitch θ", "yaw ψ"], "angle [deg]", 180 / np.pi),
        (slice(9, 12), ["p", "q", "r"], "body rate [rad/s]", 1.0),
    ]
    for ax, (cols, labels, ylabel, scale) in zip(axes, panels):
        for col, label in zip(range(cols.start, cols.stop), labels):
            ax.plot(times, states[:, col] * scale, label=label)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right")
    axes[-1].set_xlabel("time [s]")
    fig.suptitle(title)
    fig.tight_layout()
    save(fig, path)


def plot_body_rates(times, rates, title, path):
    """Plot body rates p, q, r [rad/s] against time. rates: shape (n, 3)."""
    fig, ax = plt.subplots(figsize=(8, 4))
    for col, label in enumerate(["p (about x)", "q (about y)", "r (about z)"]):
        ax.plot(times, rates[:, col], label=label)
    ax.set_xlabel("time [s]")
    ax.set_ylabel("body rate [rad/s]")
    ax.set_title(title)
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")
    fig.tight_layout()
    save(fig, path)


def plot_tracking(times, states, refs, mode, title, path):
    """Plot what the controller was asked to do (dashed) against what happened (solid).

    Args:
        times:  shape (n,) [s]
        states: shape (n, 16) plant states
        refs:   shape (n, 6) references at each time: [x, y, z, roll, pitch, yaw] [m, rad]
        mode:   "position" (panels: x, y, z, yaw, position error) or
                "attitude" (panels: roll, pitch, yaw, position drift)
        title, path: as plot_states
    """
    deg = 180 / np.pi
    if mode == "position":
        # (state column, reference column, label, unit scale, unit)
        rows = [(0, 0, "x", 1.0, "m"), (1, 1, "y", 1.0, "m"), (2, 2, "z", 1.0, "m"),
                (8, 5, "yaw ψ", deg, "deg")]
    else:
        rows = [(6, 3, "roll φ", deg, "deg"), (7, 4, "pitch θ", deg, "deg"),
                (8, 5, "yaw ψ", deg, "deg")]

    fig, axes = plt.subplots(len(rows) + 1, 1, figsize=(8, 2.2 * (len(rows) + 1)),
                             sharex=True)
    for ax, (col, ref_col, label, scale, unit) in zip(axes, rows):
        ax.plot(times, states[:, col] * scale, label=label)
        ax.plot(times, refs[:, ref_col] * scale, "k--", linewidth=1, label="reference")
        ax.set_ylabel(f"{label} [{unit}]")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right")

    ax = axes[-1]
    if mode == "position":
        error = np.linalg.norm(states[:, 0:3] - refs[:, 0:3], axis=1)
        ax.plot(times, error, color="tab:red")
        ax.set_ylabel("|position error| [m]")
    else:
        for col, label in zip(range(3), ["x", "y", "z"]):
            ax.plot(times, states[:, col] - states[0, col], label=label)
        ax.set_ylabel("position drift [m]")
        ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("time [s]")
    fig.suptitle(title)
    fig.tight_layout()
    save(fig, path)


def plot_rotors(times, states, commands, omega_min, omega_max, title, path):
    """Plot each rotor's commanded speed (as held by the zero-order hold) and actual speed.

    Args:
        times:    shape (n + 1,) [s]
        states:   shape (n + 1, 16); columns 12-15 are the actual rotor speeds [rad/s]
        commands: shape (n, 4) [rad/s]; commands[i] is held from times[i] to times[i + 1]
        omega_min, omega_max: rotor speed limits [rad/s], drawn as grey lines
    """
    fig, axes = plt.subplots(4, 1, figsize=(8, 9), sharex=True)
    for i, ax in enumerate(axes):
        # Repeat the last command so the staircase reaches the end of the run.
        held = np.append(commands[:, i], commands[-1, i])
        ax.plot(times, held, drawstyle="steps-post", color="tab:orange", label="command")
        ax.plot(times, states[:, 12 + i], color="tab:blue", label="actual")
        for limit in (omega_min, omega_max):
            ax.axhline(limit, color="grey", linewidth=0.8, linestyle=":")
        # Zoom to the data; a limit line shows only if the speeds come near it.
        low = min(held.min(), states[:, 12 + i].min())
        high = max(held.max(), states[:, 12 + i].max())
        margin = max(0.1 * (high - low), 10.0)
        ax.set_ylim(low - margin, high + margin)
        ax.set_ylabel(f"rotor {i + 1} [rad/s]")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right")
    axes[-1].set_xlabel("time [s]")
    fig.suptitle(title + "  (dotted: speed limits, if in range)")
    fig.tight_layout()
    save(fig, path)


def save(fig, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=120)
    plt.close(fig)
