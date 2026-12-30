"""Step 2 checks on the open-loop plant (step 2 gate). Experiments: tools/step2_checks.py;
measured values are logged in results.md, Part B."""

import pytest

from quadsim.params import load_vehicle, without_drag
from tools import step2_checks as checks


@pytest.fixture(scope="module")
def params():
    return load_vehicle()


def test_open_loop_hover_holds(params):
    # Exactly at trim, nothing should move (only rounding error, ~1e-15).
    pos_dev, angle_dev = checks.check_open_loop_hover(params)
    assert pos_dev < 1e-9
    assert angle_dev < 1e-9


def test_tilted_hover_drifts_as_predicted(params):
    # 1 deg roll, no torque: drifts 2.14 m sideways in 5 s, exactly as -1/2 g sin(1 deg) t^2.
    y, y_expected, _, _ = checks.check_tilted_hover_drifts(without_drag(params))   # formula is drag-free
    assert y == pytest.approx(y_expected, rel=1e-6)
    assert abs(y) > 2.0


def test_tiny_rotor_mismatch_diverges(params):
    # 1 rad/s (0.05 %) extra on one rotor: with no controller the vehicle tips over and drifts.
    tilt_deg, drift, _, _ = checks.check_rotor_mismatch_diverges(params)
    assert tilt_deg > 10.0
    assert drift > 0.1


def test_roll_torque_command_gives_expected_roll_acceleration(params):
    p_dot_at_speed, expected, p_dot_commanded = checks.check_roll_torque_from_mixer(params)
    assert p_dot_at_speed == pytest.approx(expected, rel=1e-9)
    # Motor lag: at the instant of the command the rotors haven't sped up yet, so no torque.
    assert p_dot_commanded == pytest.approx(0.0, abs=1e-9)


def test_saturation_respected_with_lag(params):
    max_speed, final_speed = checks.check_saturation_with_lag(params)
    assert max_speed <= params.omega_max
    assert final_speed > 0.99 * params.omega_max   # 1 s = 15 time constants: essentially there
