"""Sensor noise (step 5d): what the controller measures instead of the true state.

Model (results.md A5, Amendment 1): independent zero-mean Gaussian white noise, a fresh draw for
every channel at every control step, added to the true values. The controllers only read

    position x[0:3]   -> noise sigma_position [m]
    angles   x[6:9]   -> noise sigma_angles   [rad]
    rates    x[9:12]  -> noise sigma_rates    [rad/s]

so only those nine entries get noise. Velocity x[3:6] and rotor speeds x[12:16] are passed
through unchanged: no controller uses them (the PID's D terms difference the measured position
and angles), and the noise model in Amendment 1 does not define them. The LQR in step 6 will
need a measured velocity: that is an open item in the amendment.

The levels are in config/sensors.yaml, with their sources.
"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

DEFAULT_SENSORS_FILE = Path(__file__).resolve().parent.parent / "config" / "sensors.yaml"


@dataclass(frozen=True)
class NoiseLevels:
    """Standard deviation of the measurement noise on each group of channels (per axis)."""
    position: float   # [m]
    angles: float     # [rad]
    rates: float      # [rad/s]


def load_noise(path: str | Path = DEFAULT_SENSORS_FILE) -> NoiseLevels:
    """Read the noise levels from the sensors YAML file."""
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)["noise"]
    return NoiseLevels(
        position=float(cfg["position"]["value"]),
        angles=float(cfg["angles"]["value"]),
        rates=float(cfg["rates"]["value"]),
    )


def measure(x: np.ndarray, noise: NoiseLevels, rng: np.random.Generator) -> np.ndarray:
    """The measured state: the true state with sensor noise added.

    Args:
        x:     true plant state, shape (16,). Must NOT be changed by this function.
        noise: NoiseLevels, the standard deviation for each group of channels
        rng:   NumPy random Generator; every random number comes from it

    Returns:
        x_meas, shape (16,), a NEW array:
            x_meas[0:3]   = x[0:3]  + noise with sigma noise.position, independent per axis
            x_meas[6:9]   = x[6:9]  + noise with sigma noise.angles,   independent per angle
            x_meas[9:12]  = x[9:12] + noise with sigma noise.rates,    independent per axis
            x_meas[3:6] and x_meas[12:16] equal to x (no noise)
    """

    # from plant
    positions = x[:3] 
    velocities = x[3:6]
    angles = x[6:9] 
    rates = x[9:12]
    rotor_speeds = x[12:]

    # add noise
    positions_meas = positions + rng.normal(0, noise.position, 3)
    angles_meas = angles + rng.normal(0, noise.angles, 3)
    rates_meas = rates + rng.normal(0, noise.rates, 3)

    # x_meas
    x_meas = np.concatenate([positions_meas, velocities, angles_meas, 
                             rates_meas, rotor_speeds])
    return x_meas
