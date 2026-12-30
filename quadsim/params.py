"""Load the vehicle parameters from config/vehicle.yaml.

Usage:
    from quadsim.params import load_vehicle
    params = load_vehicle()          # reads config/vehicle.yaml
    params.mass                      # 0.028
    params.inertia                   # 3x3 numpy array [kg m^2]

The values themselves, with their sources and derivations, are in the YAML file.
"""

from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import yaml

# config/vehicle.yaml, found relative to this file so it works from any folder.
DEFAULT_VEHICLE_FILE = Path(__file__).resolve().parent.parent / "config" / "vehicle.yaml"


@dataclass(frozen=True)
class VehicleParams:
    """Everything the simulator needs to know about the vehicle. SI units.

    frozen=True means the values cannot be changed after loading (params.mass = 1 raises an
    error). For parameter mismatch later we make a modified copy instead of editing in place.
    """
    mass: float                  # [kg]
    inertia: np.ndarray          # (3, 3) inertia matrix in the body frame [kg m^2]
    gravity: float               # [m/s^2]
    arm_length: float            # centre of mass to rotor axis [m]
    moment_arm_xy: float         # rotor to body x (or y) axis, X configuration [m]
    k_thrust: float              # k_T in T = k_T * omega^2 [N/(rad/s)^2]
    k_torque: float              # k_Q in Q = k_Q * omega^2 [N m/(rad/s)^2]
    motor_time_constant: float   # first-order motor lag tau [s]
    omega_min: float             # rotor speed limits [rad/s]
    omega_max: float
    linear_drag: np.ndarray      # (3,) [cx, cy, cz] drag force = -c * v_body [N s/m]


def load_vehicle(path: str | Path = DEFAULT_VEHICLE_FILE) -> VehicleParams:
    """Read the vehicle YAML file and return a VehicleParams."""
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    pub = cfg["published"]
    der = cfg["derived"]
    return VehicleParams(
        mass=float(pub["mass"]["value"]),
        inertia=np.diag(der["inertia_diagonal"]["value"]),   # diagonal only (decision, C1)
        gravity=float(cfg["gravity"]["value"]),
        arm_length=float(der["arm_length"]["value"]),
        moment_arm_xy=float(der["moment_arm_xy"]["value"]),
        k_thrust=float(der["thrust_coefficient"]["value"]),
        k_torque=float(der["torque_coefficient"]["value"]),
        motor_time_constant=float(der["motor_time_constant"]["value"]),
        omega_min=float(der["rotor_speed_limits"]["min"]),
        omega_max=float(der["rotor_speed_limits"]["max"]),
        linear_drag=np.array(der["linear_drag"]["value"], dtype=float),
    )


def without_drag(params: VehicleParams) -> VehicleParams:
    """A copy of params with the drag coefficients set to zero.

    Used by the step 1-3 verification checks, which compare against drag-free textbook
    formulas (free fall, -1/2 g sin(1 deg) t^2). From step 5 the normal plant has drag.
    """
    return replace(params, linear_drag=np.zeros(3))
