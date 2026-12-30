"""Load the scenarios in config/scenarios.yaml and turn each into an initial state and a
reference (the setpoint at any time t).

Usage:
    from quadsim.scenarios import load_scenario
    sc = load_scenario("T4")
    x0 = sc.initial_state(params)      # plant state, shape (16,)
    sp = sc.reference(1.5)             # Setpoint at t = 1.5 s
    sp.position, sp.yaw                # [m], [rad]

The file format is described at the top of config/scenarios.yaml.
"""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from quadsim.plant import hover_trim

DEFAULT_SCENARIO_FILE = Path(__file__).resolve().parent.parent / "config" / "scenarios.yaml"
SUITES = ("checks", "tuning_suite", "evaluation_suite", "monte_carlo")
HOVER_POSITION = (0.0, 0.0, 1.0)   # results.md A0


@dataclass
class Setpoint:
    """What the controller is asked to do at one instant.

    position: shape (3,) [m], inertial (used in "position" mode)
    roll, pitch: [rad] (used only in "attitude" mode; in position mode the position loop
                 chooses roll and pitch itself, so these stay 0)
    yaw:      [rad] (used in both modes)
    """
    position: np.ndarray
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


@dataclass
class Scenario:
    """One scenario from the YAML file. See config/scenarios.yaml for what each field means."""
    name: str
    suite: str
    description: str
    duration: float
    mode: str
    start_position: np.ndarray            # (3,) [m]
    start_attitude: np.ndarray            # (3,) roll, pitch, yaw [rad]
    steps: list = field(default_factory=list)
    path: dict | None = None
    effects: str = "none"
    wind: dict | None = None
    seed: int | None = None
    open_loop_offset: np.ndarray = field(default_factory=lambda: np.zeros(4))

    def initial_state(self, params) -> np.ndarray:
        """Plant state (16,) at t = 0: the hover trim at the start position, with the start
        attitude. Rotors at the trim speed."""
        x0, _ = hover_trim(params, self.start_position)
        x0[6:9] = self.start_attitude
        return x0

    def reference(self, t: float) -> Setpoint:
        """The setpoint at time t [s]."""
        if self.path is not None:
            if self.path["kind"] == "waypoints":
                position = waypoint_position(t, self.path)
            elif self.path["kind"] == "figure8":
                position = figure8_position(t, self.path)
            else:
                raise ValueError(f"unknown path kind {self.path['kind']!r}")
            return Setpoint(position=position, yaw=self.start_attitude[2])

        # Start from the initial values, then apply every step whose time has come.
        sp = Setpoint(position=self.start_position.copy(),
                      roll=self.start_attitude[0],
                      pitch=self.start_attitude[1],
                      yaw=self.start_attitude[2])
        for step in self.steps:
            if t >= step["at"]:
                if "position" in step:
                    sp.position = np.array(step["position"], dtype=float)
                if "roll_deg" in step:
                    sp.roll = np.deg2rad(step["roll_deg"])
                if "pitch_deg" in step:
                    sp.pitch = np.deg2rad(step["pitch_deg"])
                if "yaw_deg" in step:
                    sp.yaw = np.deg2rad(step["yaw_deg"])
        return sp


def waypoint_position(t: float, path: dict) -> np.ndarray:
    """Position on a waypoint path at time t.

    Holds points[0] until `start`; then moves in a straight line to each next point at
    `speed`, holding `hold` seconds on arrival. After the last hold it stays at the last point.
    """
    points = [np.array(p, dtype=float) for p in path["points"]]
    t_leg_start = path["start"]
    if t < t_leg_start:
        return points[0].copy()
    for p_from, p_to in zip(points[:-1], points[1:]):
        travel_time = np.linalg.norm(p_to - p_from) / path["speed"]
        t_arrive = t_leg_start + travel_time
        if t < t_arrive:
            fraction = (t - t_leg_start) / travel_time
            return p_from + fraction * (p_to - p_from)
        t_leg_start = t_arrive + path["hold"]
        if t < t_leg_start:
            return p_to.copy()
    return points[-1].copy()


def figure8_position(t: float, path: dict) -> np.ndarray:
    """Figure-8: x = a_x sin(2 pi t / T), y = a_y sin(4 pi t / T), z constant."""
    T = path["period"]
    return np.array([path["x_amplitude"] * np.sin(2 * np.pi * t / T),
                     path["y_amplitude"] * np.sin(4 * np.pi * t / T),
                     path["z"]])


def load_all(path: str | Path = DEFAULT_SCENARIO_FILE) -> dict:
    """Every scenario in the file, as {name: Scenario}, in file order."""
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    scenarios = {}
    for suite in SUITES:
        for name, entry in (cfg.get(suite) or {}).items():
            if name in scenarios:
                raise ValueError(f"scenario name {name!r} is used twice")
            scenarios[name] = _build(name, suite, entry)
    return scenarios


def load_scenario(name: str, path: str | Path = DEFAULT_SCENARIO_FILE) -> Scenario:
    """One scenario by name, e.g. "T4" or "check_hover"."""
    scenarios = load_all(path)
    if name not in scenarios:
        raise KeyError(f"no scenario {name!r}; choose from {', '.join(scenarios)}")
    return scenarios[name]


def _build(name: str, suite: str, entry: dict) -> Scenario:
    """Turn one YAML entry into a Scenario, filling in defaults and converting degrees."""
    initial = entry.get("initial") or {}
    reference = entry.get("reference") or {}
    if "steps" in reference and "path" in reference:
        raise ValueError(f"{name}: give reference steps or a path, not both")
    if entry["mode"] not in ("position", "attitude"):
        raise ValueError(f"{name}: mode must be 'position' or 'attitude'")
    wind = entry.get("wind", "none")
    return Scenario(
        name=name,
        suite=suite,
        description=entry["description"],
        duration=float(entry["duration"]),
        mode=entry["mode"],
        start_position=np.array(initial.get("position", HOVER_POSITION), dtype=float),
        start_attitude=np.deg2rad(np.array(initial.get("attitude_deg", [0.0, 0.0, 0.0]),
                                           dtype=float)),
        steps=reference.get("steps", []),
        path=reference.get("path"),
        effects=entry.get("effects", "none"),
        wind=None if wind == "none" else wind,
        seed=entry.get("seed"),
        open_loop_offset=np.array(entry.get("open_loop", [0.0, 0.0, 0.0, 0.0]), dtype=float),
    )
