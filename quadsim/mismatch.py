"""Parameter mismatch (step 5e): the PLANT's parameters differ from the ones the controller uses.

The controller is always built from the nominal VehicleParams (config/vehicle.yaml). For a
mismatch run the plant gets a modified COPY, so the controller's idea of the vehicle (its hover
thrust m g, its inverse mixer with k_T and k_Q) is a little wrong, as on a real vehicle.

What is varied, and by how much (results.md A4, the Monte Carlo design): each factor is an
independent uniform draw from [1 - s, 1 + s]

    mass                 s = 0.20
    inertia              s = 0.20, one factor for each diagonal entry (Ixx, Iyy, Izz)
    k_thrust (k_T)       s = 0.10
    k_torque (k_Q)       s = 0.10
    motor_time_constant  s = 0.30

Everything else (gravity, arm lengths, rotor speed limits, drag) is unchanged.

VehicleParams is frozen, so a new copy is made with dataclasses.replace(params, field=value)
(as in quadsim/params.py, without_drag).
"""

from dataclasses import dataclass, replace

import numpy as np

from quadsim.params import VehicleParams


@dataclass(frozen=True)
class MismatchSpread:
    """Half-width s of each uniform factor [1 - s, 1 + s]. Defaults: results.md A4."""
    mass: float = 0.20
    inertia: float = 0.20
    k_thrust: float = 0.10
    k_torque: float = 0.10
    motor_time_constant: float = 0.30


def scaled_params(params: VehicleParams, mass: float = 1.0, inertia=(1.0, 1.0, 1.0),
                  k_thrust: float = 1.0, k_torque: float = 1.0,
                  motor_time_constant: float = 1.0) -> VehicleParams:
    """A copy of params with chosen parameters multiplied by fixed factors.

    For hand-picked mismatch cases, e.g. scaled_params(params, mass=1.2) is "20 % heavier".

    Args:
        params:              the nominal VehicleParams. Must NOT be changed.
        mass:                factor on params.mass
        inertia:             three factors (Ixx, Iyy, Izz) on the DIAGONAL of params.inertia;
                             the result must still be a (3, 3) diagonal matrix
        k_thrust, k_torque:  factors on params.k_thrust, params.k_torque
        motor_time_constant: factor on params.motor_time_constant

    Returns:
        a new VehicleParams; every other field equal to params
    """

    # diagonal matrix times a diagonal matrix multiplies the matching diagonal entries
    inertia_diag = np.diag(inertia)

    new_params = replace(params, mass = params.mass * mass, 
                                 inertia = inertia_diag @ params.inertia,
                                 k_thrust = params.k_thrust * k_thrust,
                                 k_torque = params.k_torque * k_torque,
                                 motor_time_constant =
                                 params.motor_time_constant * motor_time_constant)
    return new_params


def random_mismatch(params: VehicleParams, rng: np.random.Generator,
                    spread: MismatchSpread = MismatchSpread()) -> tuple[VehicleParams, dict]:
    """A randomly mismatched copy of params: every factor drawn uniformly from [1 - s, 1 + s].

    Args:
        params: the nominal VehicleParams. Must NOT be changed.
        rng:    NumPy random Generator; every random number comes from it
        spread: MismatchSpread, the half-width s for each parameter

    Returns:
        (plant_params, factors):
            plant_params: the new VehicleParams (use scaled_params to build it)
            factors:      the factors that were drawn, as a dict with keys "mass",
                          "inertia" (3 numbers), "k_thrust", "k_torque",
                          "motor_time_constant", so a run can log what it used
    """

    mass_factor = rng.uniform(1 - spread.mass, 1 + spread.mass)
    inertia_factor = rng.uniform(1 - spread.inertia, 1 + spread.inertia, 3)
    k_thrust_factor = rng.uniform(1 - spread.k_thrust, 1 + spread.k_thrust)
    k_torque_factor = rng.uniform(1 - spread.k_torque, 1 + spread.k_torque)
    motor_time_c_factor = rng.uniform(1 - spread.motor_time_constant,
                                      1 + spread.motor_time_constant)

    plant_params = scaled_params(params, mass_factor, inertia_factor, 
                                 k_thrust_factor, k_torque_factor, motor_time_c_factor)

    factors = {"mass": mass_factor,
               "inertia": inertia_factor,
               "k_thrust": k_thrust_factor,
               "k_torque": k_torque_factor,
               "motor_time_constant": motor_time_c_factor}

    return plant_params, factors
