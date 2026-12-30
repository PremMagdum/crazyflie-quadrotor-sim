"""3D animation of a run, saved as a GIF.

    from tools.animate import animate
    animate(times, states, "outputs/T4/animation.gif", refs=refs, params=params)

Draws the vehicle as an X (the two arms) with a ring at each rotor, the front arms in red,
the path flown so far as a trail (with its shadow on the floor, to help judge depth), and the
reference position as a black cross. The vehicle is drawn bigger than life (`scale`), because
the real one is only 9 cm across: by default it is scaled to about 15 % of the scene.
"""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # draw to files without opening a window
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402

from quadsim.dynamics import rotation_matrix  # noqa: E402


def animate(times, states, path, refs=None, params=None, title="", fps=25, speed=1.0,
            scale=None, max_frames=None):
    """Save a GIF of the run.

    Args:
        times:  shape (n,) [s], evenly spaced
        states: shape (n, 12 or more), state order as dynamics.py
        path:   where to save the .gif (folders are created if needed)
        refs:   optional, shape (n, 6) [x, y, z, roll, pitch, yaw]; the position is drawn
        params: VehicleParams (for the rotor positions); without it, d = 0.0325 m is used
        title:  shown above the plot
        fps:    frames per second of the GIF
        speed:  playback speed (1.0 = real time, 2.0 = twice as fast)
        scale:  how much bigger than life to draw the vehicle (default: at least 4x, and
                about 15 % of the scene's width)
        max_frames: optional cap on the number of frames (for quick tests)

    Returns:
        the number of frames written
    """
    dt = times[1] - times[0]
    stride = max(1, round(speed / (fps * dt)))   # physics steps per GIF frame
    frames = list(range(0, len(times), stride))
    if max_frames is not None:
        frames = frames[:max_frames]

    d = params.moment_arm_xy if params is not None else 0.0325
    centre, half = _scene_box(states, refs)
    if scale is None:
        tip_to_tip = 2 * np.sqrt(2) * d
        scale = max(4.0, 0.15 * (2 * half) / tip_to_tip)
    # Rotor centres in the body frame (rotors.py numbering): front-right, rear-right,
    # rear-left, front-left.
    rotors_body = scale * np.array([[d, -d, 0.0], [-d, -d, 0.0], [-d, d, 0.0], [d, d, 0.0]])
    ring_angle = np.linspace(0, 2 * np.pi, 17)
    ring_body = 0.6 * scale * d * np.stack([np.cos(ring_angle), np.sin(ring_angle),
                                            np.zeros_like(ring_angle)], axis=1)

    fig = plt.figure(figsize=(6, 6))
    ax = fig.add_subplot(projection="3d")
    ax.set_xlim(centre[0] - half, centre[0] + half)
    ax.set_ylim(centre[1] - half, centre[1] + half)
    ax.set_zlim(centre[2] - half, centre[2] + half)
    ax.set_box_aspect((1, 1, 1))   # equal scale on x, y, z so the vehicle is not stretched
    floor = centre[2] - half
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.set_major_locator(MaxNLocator(5))   # at most about 5 tick labels per axis
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.set_title(f"{title}\n(vehicle drawn {scale:.0f}× life size)", fontsize=10)

    (trail,) = ax.plot([], [], [], color="tab:blue", linewidth=1, alpha=0.6)
    (shadow,) = ax.plot([], [], [], color="grey", linewidth=1, alpha=0.4)
    (arm_front,) = ax.plot([], [], [], color="tab:red", linewidth=3)
    (arm_back,) = ax.plot([], [], [], color="black", linewidth=3)
    rings = [ax.plot([], [], [], color="grey", linewidth=1)[0] for _ in range(4)]
    (ref_marker,) = ax.plot([], [], [], "kx", markersize=8)
    clock = ax.text2D(0.02, 0.95, "", transform=ax.transAxes)

    def draw(k):
        x = states[k]
        centre = x[0:3]
        R = rotation_matrix(x[6], x[7], x[8])
        rotors = centre + rotors_body @ R.T          # each row: R @ r_body + centre
        # Front arms: centre to rotors 1 and 4. Back arms: centre to rotors 2 and 3.
        arm_front.set_data_3d(*np.stack([rotors[0], centre, rotors[3]]).T)
        arm_back.set_data_3d(*np.stack([rotors[1], centre, rotors[2]]).T)
        for ring, r in zip(rings, rotors):
            ring.set_data_3d(*(r + ring_body @ R.T).T)
        trail.set_data_3d(*states[: k + 1, 0:3].T)
        shadow.set_data_3d(states[: k + 1, 0], states[: k + 1, 1],
                           np.full(k + 1, floor))
        if refs is not None:
            ref_marker.set_data_3d([refs[k, 0]], [refs[k, 1]], [refs[k, 2]])
        clock.set_text(f"t = {times[k]:.2f} s")
        return [trail, shadow, arm_front, arm_back, ref_marker, clock, *rings]

    anim = FuncAnimation(fig, draw, frames=frames, blit=False)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    anim.save(path, writer=PillowWriter(fps=fps))
    plt.close(fig)
    return len(frames)


def _scene_box(states, refs, margin=0.15):
    """Centre and half-width [m] of a cube that holds the whole path (and the reference)
    with `margin` to spare; at least 0.5 m across."""
    points = states[:, 0:3]
    if refs is not None:
        points = np.vstack([points, refs[:, 0:3]])
    low = points.min(axis=0) - margin
    high = points.max(axis=0) + margin
    centre = (low + high) / 2
    half = max((high - low).max() / 2, 0.25)
    return centre, half
