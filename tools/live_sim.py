"""The simulation behind the interactive mode, with no window or keyboard in it (so it can be
tested). A personal tool, not part of the project's results.

LiveSim runs the plant and controllers UNCHANGED. It does the same job as quadsim/sim.py
(physics at 1 kHz, controller at 500 Hz, command held in between), but a bit at a time, because
nobody knows in advance what the pilot will do.

The pilot moves a TARGET (position and yaw); the controller then flies the vehicle to it.

    sim = LiveSim("lqr")
    sim.stick = np.array([1, 0, 0, 0])     # full forward
    sim.advance(1 / 60)                    # simulate one screen frame's worth of time
    sim.x                                  # the plant state (16,), as everywhere else

Not modelled (same as the rest of the simulator): ground contact. Touching the floor counts as a
crash and stops the run until reset().
"""

import math

import numpy as np

from quadsim.integrator import rk4_step
from quadsim.metrics import tilt_angle
from quadsim.mismatch import scaled_params
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim, plant_derivative
from quadsim.scenarios import Setpoint
from quadsim.sensors import load_noise, measure
from tools.run_scenario import make_controller

DT_PHYSICS = 0.001                      # [s] 1 kHz, as quadsim/sim.py
STEPS_PER_CONTROL = 2                   # controller at 500 Hz
DT_CONTROL = DT_PHYSICS * STEPS_PER_CONTROL
MAX_CATCH_UP = 0.1                      # [s] most time simulated per frame; beyond this the
                                        # simulation runs slow instead of freezing the window

START = np.array([0.0, 0.0, 1.0])       # [m]
SPEED = np.array([1.0, 1.0, 0.7])       # [m/s] target speed at full stick: forward, left, up
YAW_SPEED = 0.8                         # [rad/s] target yaw rate at full stick
LEASH = 2.0                             # [m] the target can't get further ahead than this
MIN_HEIGHT, MAX_HEIGHT = 0.3, 6.0       # [m] limits on the target's height
CRASH_TILT = math.radians(100)          # [rad] past this the vehicle counts as lost

PAYLOAD_MASS_FACTOR = 1.2               # results.md A4: the edge of the Monte Carlo mass range
WINDS = ("calm", "steady", "gusts")
STEADY_WIND = np.array([2.0, 0.0, 0.0]) # [m/s] as the standard step gust
GUST_SIGMA, GUST_TIME = 1.0, 1.0        # [m/s], [s] as the standard random gusts
SHOVE_SPEED = 1.5                       # [m/s] sideways speed added by a shove


class PilotTarget:
    """The setpoint the pilot moves. It looks like a scenario, so tools.run_scenario's
    make_controller can build the controllers for it exactly as for any other run."""
    name = "interactive"
    mode = "position"
    duration = 0.0

    def __init__(self):
        self.position = START.copy()
        self.yaw = 0.0

    def reference(self, t):
        return Setpoint(position=self.position, yaw=self.yaw)


class GustStream:
    """quadsim.disturbances.random_wind one step at a time (same formula, same numbers)."""

    def __init__(self, sigma, time_constant, dt, rng):
        self.rng = rng
        self.a = math.exp(-dt / time_constant)
        self.kick = sigma * math.sqrt(1 - self.a**2)
        self.wind = np.zeros(3)
        self.wind[:2] = rng.normal(0, sigma, 2)

    def next(self):
        """The wind for this physics step, shape (3,) [m/s]; then move on one step."""
        now = self.wind.copy()
        self.wind[:2] = self.a * self.wind[:2] + self.kick * self.rng.standard_normal(2)
        return now


class LiveSim:
    def __init__(self, controller="lqr", seed=0):
        self.nominal = load_vehicle()                 # what the controllers believe
        self.noise = load_noise()
        self.controller_name = controller
        self.wind_name = "calm"
        self.noisy = False
        self.payload = False
        self.rng = np.random.default_rng(seed)
        self.gusts = GustStream(GUST_SIGMA, GUST_TIME, DT_PHYSICS, self.rng)
        self.reset()

    # ---- what the pilot can do -------------------------------------------------------------
    def reset(self):
        """Back to hover at the start. Wind, noise, payload and controller choice are kept."""
        self.x, _ = hover_trim(self.nominal, START)
        self.t = 0.0
        self.owed = 0.0                               # wall time not simulated yet [s]
        self.stick = np.zeros(4)                      # forward, left, up, yaw left; each -1..1
        self.wind = np.zeros(3)
        self.crash = None                             # or the reason, as text
        self.target = PilotTarget()
        self.command = self.x[12:16].copy()
        self._build_controller()

    def switch_controller(self):
        """Hand over in flight. The new controller starts with empty integrators."""
        self.controller_name = "pid" if self.controller_name == "lqr" else "lqr"
        self._build_controller()

    def next_wind(self):
        self.wind_name = WINDS[(WINDS.index(self.wind_name) + 1) % len(WINDS)]

    def toggle_noise(self):
        self.noisy = not self.noisy

    def toggle_payload(self):
        """+20 % mass on the plant. The controllers are not told."""
        self.payload = not self.payload

    def shove(self):
        """A sudden push in a random horizontal direction."""
        angle = self.rng.uniform(0, 2 * math.pi)
        self.x = self.x.copy()
        self.x[3:5] += SHOVE_SPEED * np.array([math.cos(angle), math.sin(angle)])

    # ---- running ---------------------------------------------------------------------------
    @property
    def plant(self):
        return scaled_params(self.nominal, mass=PAYLOAD_MASS_FACTOR) if self.payload \
            else self.nominal

    def advance(self, wall_dt):
        """Simulate wall_dt seconds, in whole control steps; the remainder is carried over."""
        if self.crash:
            return
        self.owed += min(wall_dt, MAX_CATCH_UP)
        plant = self.plant
        while self.owed >= DT_CONTROL and not self.crash:
            self.owed -= DT_CONTROL
            self._control_step(plant)

    def _build_controller(self):
        self.controller = make_controller(self.controller_name, self.target, self.nominal)

    def _control_step(self, plant):
        self._move_target()
        measured = measure(self.x, self.noise, self.rng) if self.noisy else self.x
        self.command = self.controller(self.t, measured)
        for _ in range(STEPS_PER_CONTROL):
            self.wind = self._wind_now()
            f = lambda t, x, u, p: plant_derivative(t, x, u, p, self.wind)
            self.x = rk4_step(f, self.t, self.x, self.command, DT_PHYSICS, plant)
            self.t += DT_PHYSICS
        self._check_crash()

    def _wind_now(self):
        if self.wind_name == "steady":
            return STEADY_WIND
        if self.wind_name == "gusts":
            return self.gusts.next()
        return np.zeros(3)

    def _move_target(self):
        """Move the target with the stick. Forward and left are relative to the target's yaw."""
        forward, left, up = np.clip(self.stick[:3], -1, 1) * SPEED
        self.target.yaw += float(np.clip(self.stick[3], -1, 1)) * YAW_SPEED * DT_CONTROL
        c, s = math.cos(self.target.yaw), math.sin(self.target.yaw)
        position = self.target.position + DT_CONTROL * np.array(
            [c * forward - s * left, s * forward + c * left, up])
        if np.any(self.stick[:3]):                    # only a moving target is held back
            gap = position - self.x[:3]
            distance = np.linalg.norm(gap)
            if distance > LEASH:
                position = self.x[:3] + gap * LEASH / distance
        position[2] = np.clip(position[2], MIN_HEIGHT, MAX_HEIGHT)
        self.target.position = position

    def _check_crash(self):
        if not np.all(np.isfinite(self.x)):
            self.crash = "the simulation blew up"
        elif self.x[2] <= 0:
            self.crash = "hit the ground"
        elif tilt_angle(self.x[6], self.x[7]) > CRASH_TILT:
            self.crash = "flipped over"
