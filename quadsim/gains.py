"""Load the cascaded PID gains from config/pid_gains.yaml.

    from quadsim.gains import load_pid_gains
    gains = load_pid_gains()
    gains["rate"]["p"]           # (kp, ki, kd) for the roll-rate loop
    gains["attitude"]["phi"]     # (kp, ki, kd) for the roll-angle loop, or None if not chosen
    gains["attitude_rate_max"]   # (3,) rate-setpoint limits [rad/s], or None if not chosen
    gains["altitude"]            # (kp, ki, kd) for the height loop, or None if not chosen
    gains["altitude_accel_max"]  # limit on |a_z_des| [m/s^2] (a float), or None if not chosen
    gains["position"]            # {"x": (kp, ki, kd), "y": (kp, ki, kd)}, or None if not chosen
    gains["position_accel_max"]  # limit on |a_x_des|, |a_y_des| [m/s^2], or None
    gains["position_tilt_max"]   # limit on |phi_des|, |theta_des| [rad], or None
    gains["altitude_form"]       # "pid" (P on the error, the default) or "ipd" (P on the
    gains["position_form"]       #  measurement, only I on the error; step 5f)

A loop whose gains are still null in the file comes back as None, so the caller can say
clearly which gains are missing instead of crashing somewhere later.
"""

from pathlib import Path

import yaml

# config/pid_gains.yaml, found relative to this file so it works from any folder.
DEFAULT_GAINS_FILE = Path(__file__).resolve().parent.parent / "config" / "pid_gains.yaml"

RATE_AXES = ("p", "q", "r")
ATTITUDE_AXES = ("phi", "theta", "psi")
POSITION_AXES = ("x", "y")


def _number(value):
    """A YAML number -> float; None stays None."""
    return None if value is None else float(value)


def _three_numbers(value, where):
    """[a, b, c] from the YAML -> a tuple of 3 floats; None stays None."""
    if value is None:
        return None
    if len(value) != 3:
        raise ValueError(f"{where} must have 3 numbers, got {value!r}")
    return tuple(float(v) for v in value)


def _loop(cfg, axes, where):
    """One loop's gains: a dict axis -> (kp, ki, kd), or None if any axis is still null."""
    gains = {axis: _three_numbers(cfg.get(axis), f"{where}.{axis}") for axis in axes}
    if any(g is None for g in gains.values()):
        return None
    return gains


FORMS = ("pid", "ipd")


def _form(cfg, where):
    """The loop's form from the YAML ("pid" if not given)."""
    form = cfg.get("form", "pid")
    if form not in FORMS:
        raise ValueError(f"{where}.form must be one of {FORMS}, got {form!r}")
    return form


def load_pid_gains(path: str | Path = DEFAULT_GAINS_FILE) -> dict:
    """Read the gains file. Returns a dict with the keys listed at the top of this file."""
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    attitude = cfg.get("attitude") or {}
    altitude = cfg.get("altitude") or {}
    position = cfg.get("position") or {}
    return {
        "rate": _loop(cfg.get("rate") or {}, RATE_AXES, "rate"),
        "attitude": _loop(attitude, ATTITUDE_AXES, "attitude"),
        "attitude_rate_max": _three_numbers(attitude.get("rate_max"), "attitude.rate_max"),
        "altitude": _three_numbers(altitude.get("z"), "altitude.z"),
        "altitude_accel_max": _number(altitude.get("accel_max")),
        "position": _loop(position, POSITION_AXES, "position"),
        "position_accel_max": _number(position.get("accel_max")),
        "position_tilt_max": _number(position.get("tilt_max")),
        "altitude_form": _form(altitude, "altitude"),
        "position_form": _form(position, "position"),
    }
