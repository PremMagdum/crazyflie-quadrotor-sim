"""Load the LQR weights from config/lqr_weights.yaml and build Q and R.

    from quadsim.lqr_weights import load_lqr_weights, weight_matrices
    weights = load_lqr_weights()
    weights["state_limits"]        # (12,) Bryson limits for [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]
    weights["rotor_speed_weight"]  # weight on each rotor-speed state (a float, may be 0)
    weights["input_limit"]         # Bryson limit for each rotor speed command [rad/s]
    weights["integral_limits"]     # (3,) Bryson limits for the x, y, z error integrals [m s],
                                   #  or None for the plain 16-state LQR
    weights["integral_band"]       # LQRController integration band [m], or None (= always)
    weights["velocity_filter_tau"] # LQRController low-pass time constant [s], or None if not chosen
    weights["position_error_max"]  # LQRController position-error clip [m], or None if not chosen
    Q, R = weight_matrices(weights)   # Q (16, 16), or (19, 19) with integral limits; R (4, 4)
"""

from pathlib import Path

import numpy as np
import yaml

from quadsim.controllers.lqr import bryson

# config/lqr_weights.yaml, found relative to this file so it works from any folder.
DEFAULT_WEIGHTS_FILE = Path(__file__).resolve().parent.parent / "config" / "lqr_weights.yaml"

# The four groups of state limits, in state-vector order.
GROUPS = ("position", "velocity", "angles", "rates")


def load_lqr_weights(path=DEFAULT_WEIGHTS_FILE) -> dict:
    """Read the LQR weights file.

    Args:
        path: the YAML file (default config/lqr_weights.yaml)

    Returns:
        dict with "state_limits" (array, shape (12,)), "rotor_speed_weight" (float),
        "input_limit" (float), and the controller settings "velocity_filter_tau" and
        "position_error_max" (float, or None while still null in the file).

    Raises:
        ValueError: if a group does not have 3 numbers, a limit is not positive, or the rotor
                    weight is negative.
    """
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    limits = []
    for group in GROUPS:
        values = cfg["state_limits"][group]
        if len(values) != 3:
            raise ValueError(f"state_limits.{group} must have 3 numbers, got {values!r}")
        limits.extend(float(v) for v in values)
    limits = np.array(limits)

    rotor_weight = float(cfg["rotor_speed_weight"])
    input_limit = float(cfg["input_limit"])

    if np.any(limits <= 0) or input_limit <= 0:
        raise ValueError("every Bryson limit must be positive")
    if rotor_weight < 0:
        raise ValueError("rotor_speed_weight must not be negative")

    integral = cfg.get("integral_limits")
    if integral is not None:
        if len(integral) != 3:
            raise ValueError(f"integral_limits must have 3 numbers, got {integral!r}")
        integral = np.array([float(v) for v in integral])
        if np.any(integral <= 0):
            raise ValueError("every integral limit must be positive")

    ctrl = cfg.get("controller") or {}
    tau_f = ctrl.get("velocity_filter_tau")
    e_max = ctrl.get("position_error_max")
    tau_f = None if tau_f is None else float(tau_f)
    e_max = None if e_max is None else float(e_max)
    if tau_f is not None and tau_f < 0:
        raise ValueError("velocity_filter_tau must not be negative")
    if e_max is not None and e_max <= 0:
        raise ValueError("position_error_max must be positive")
    band = ctrl.get("integral_band")
    band = None if band is None else float(band)
    if band is not None and band <= 0:
        raise ValueError("integral_band must be positive")

    return {"state_limits": limits, "rotor_speed_weight": rotor_weight,
            "input_limit": input_limit, "velocity_filter_tau": tau_f,
            "position_error_max": e_max, "integral_limits": integral,
            "integral_band": band}


def weight_matrices(weights: dict):
    """Q and R for the 16-state LQR design.

    Q: Bryson weights on the 12 rigid-body states (top-left block), rotor_speed_weight on the
       diagonal for the 4 rotor speeds, zeros elsewhere.
    R: Bryson weight 1 / input_limit^2 for each of the 4 rotor speed commands.
    With integral_limits (LQI), Q is (19, 19): the Bryson weights for the 3 error integrals
    are added on the diagonal after the 16 states.

    Args:
        weights: the dict from load_lqr_weights

    Returns:
        (Q, R): Q shape (16, 16), or (19, 19) with integral limits; R shape (4, 4).
    """
    n = 16 if weights.get("integral_limits") is None else 19
    Q = np.zeros((n, n))
    Q[:12, :12] = bryson(weights["state_limits"])
    Q[12:16, 12:16] = weights["rotor_speed_weight"] * np.eye(4)
    if n == 19:
        Q[16:, 16:] = bryson(weights["integral_limits"])
    R = bryson([weights["input_limit"]] * 4)
    return Q, R
