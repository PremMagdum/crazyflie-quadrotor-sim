"""Tests for the PID gains file loader and the runner's --controller pid wiring (steps 4d-4f)."""

import math

import numpy as np
import pytest

from quadsim.gains import DEFAULT_GAINS_FILE, load_pid_gains
from quadsim.controllers.cascade import AltitudeModeController, PositionModeController
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.rotors import mixer
from quadsim.scenarios import load_scenario
from tools.run_scenario import attitude_step_report, make_controller, position_step_report

PARAMS = load_vehicle()

FULL = """
rate:
  p: [1.0e-3, 0.0, 2.0e-5]
  q: [1.0e-3, 0.0, 2.0e-5]
  r: [1.5e-3, 0.0, 4.0e-5]
attitude:
  phi: [5.0, 0.0, 0.0]
  theta: [5.0, 0.0, 0.0]
  psi: [3.0, 0.0, 0.0]
  rate_max: [2.0, 2.0, 1.0]
altitude:
  z: [1.0, 0.0, 2.0]
  accel_max: 5.0
"""


def write(tmp_path, text):
    path = tmp_path / "gains.yaml"
    path.write_text(text, encoding="utf-8")
    return path


def test_default_file_has_the_decided_rate_gains():
    # results.md C1, decided 2026-12-14
    g = load_pid_gains(DEFAULT_GAINS_FILE)
    assert g["rate"]["p"] == (8.747e-4, 0.0, 2.629e-5)
    assert g["rate"]["q"] == (8.791e-4, 0.0, 2.642e-5)
    assert g["rate"]["r"] == (1.545e-3, 0.0, 4.642e-5)


def test_full_file_loads_as_tuples(tmp_path):
    g = load_pid_gains(write(tmp_path, FULL))
    assert g["attitude"]["psi"] == (3.0, 0.0, 0.0)
    assert g["attitude_rate_max"] == (2.0, 2.0, 1.0)


def test_a_null_axis_makes_the_loop_none(tmp_path):
    g = load_pid_gains(write(tmp_path, FULL.replace("psi: [3.0, 0.0, 0.0]", "psi: null")))
    assert g["attitude"] is None
    assert g["rate"] is not None


def test_wrong_length_is_an_error(tmp_path):
    with pytest.raises(ValueError):
        load_pid_gains(write(tmp_path, FULL.replace("[5.0, 0.0, 0.0]", "[5.0, 0.0]", 1)))


def test_pid_needs_all_attitude_gains(tmp_path):
    path = write(tmp_path, FULL.replace("rate_max: [2.0, 2.0, 1.0]", "rate_max: null"))
    with pytest.raises(ValueError, match="attitude.rate_max"):
        make_controller("pid", load_scenario("T1"), PARAMS, path)


def test_altitude_gains_load(tmp_path):
    gains = load_pid_gains(write(tmp_path, FULL))
    assert gains["altitude"] == (1.0, 0.0, 2.0)
    assert gains["altitude_accel_max"] == 5.0


def test_position_mode_needs_altitude_gains(tmp_path):
    path = write(tmp_path, FULL.replace("z: [1.0, 0.0, 2.0]", "z: null"))
    with pytest.raises(ValueError, match="altitude.z"):
        make_controller("pid", load_scenario("T4"), PARAMS, path)
    path = write(tmp_path, FULL.replace("accel_max: 5.0", "accel_max: null"))
    with pytest.raises(ValueError, match="altitude.accel_max"):
        make_controller("pid", load_scenario("T4"), PARAMS, path)


def test_attitude_mode_does_not_need_altitude_gains(tmp_path):
    path = write(tmp_path, FULL.replace("z: [1.0, 0.0, 2.0]", "z: null"))
    make_controller("pid", load_scenario("T1"), PARAMS, path)        # no error


def test_pid_controller_climbs_on_t4(tmp_path):
    scenario = load_scenario("T4")
    ctrl = make_controller("pid", scenario, PARAMS, write(tmp_path, FULL))
    omega = ctrl(0.0, scenario.initial_state(PARAMS))
    # T4 asks for z 1 -> 2 m from hover: all four rotors speed up equally
    _, omega_trim = hover_trim(PARAMS)
    assert np.all(omega > omega_trim)
    assert np.ptp(omega) == pytest.approx(0.0, abs=1e-9)


def test_position_report_on_a_known_response():
    # z follows 1 + 1 m * (1 - exp(-t / 0.5)): 2 % settling = 0.5 * ln 50 = 1.956 s
    scenario = load_scenario("T4")
    times = np.arange(0, 5.0 + 1e-9, 0.001)
    states = np.zeros((len(times), 16))
    states[:, 2] = 1.0 + (1 - np.exp(-times / 0.5))
    commands = np.full((len(times) - 1, 4), 1900.0)
    (row,) = position_step_report(scenario, times, states, commands, PARAMS)
    assert row["axis"] == "z"
    assert (row["from"], row["to"]) == (1.0, 2.0)
    assert row["metrics"]["settling_time"] == pytest.approx(0.5 * math.log(50), abs=2e-3)
    assert row["metrics"]["overshoot_pct"] == pytest.approx(0.0, abs=1e-9)


def test_pid_controller_runs_on_t1(tmp_path):
    scenario = load_scenario("T1")
    ctrl = make_controller("pid", scenario, PARAMS, write(tmp_path, FULL))
    omega = ctrl(0.0, scenario.initial_state(PARAMS))
    assert omega.shape == (4,)
    # T1 asks for +10 deg roll from level: the left rotors (3, 4) must speed up
    assert min(omega[2], omega[3]) > max(omega[0], omega[1])


def test_attitude_report_on_a_known_response():
    # roll follows 10 deg * (1 - exp(-t / 0.2)): 2 % settling = 0.2 * ln 50 = 0.782 s
    scenario = load_scenario("T1")
    times = np.arange(0, 5.0 + 1e-9, 0.001)
    states = np.zeros((len(times), 16))
    states[:, 6] = math.radians(10.0) * (1 - np.exp(-times / 0.2))
    commands = np.full((len(times) - 1, 4), 1900.0)
    (row,) = attitude_step_report(scenario, times, states, commands, PARAMS)
    assert row["angle"] == "roll"
    assert row["to"] == pytest.approx(math.radians(10.0))
    assert row["metrics"]["settling_time"] == pytest.approx(0.2 * math.log(50), abs=2e-3)
    assert row["metrics"]["overshoot_pct"] == pytest.approx(0.0, abs=1e-9)
    assert row["saturated_pct"] == 0.0


POSITION = """
position:
  x: [0.5, 0.0, 1.2]
  y: [0.5, 0.0, 1.2]
  accel_max: 3.0
  tilt_max: 0.35
"""


def test_position_gains_load(tmp_path):
    gains = load_pid_gains(write(tmp_path, FULL + POSITION))
    assert gains["position"] == {"x": (0.5, 0.0, 1.2), "y": (0.5, 0.0, 1.2)}
    assert gains["position_accel_max"] == 3.0
    assert gains["position_tilt_max"] == 0.35


def test_no_position_gains_falls_back_to_height_only(tmp_path, capsys):
    ctrl = make_controller("pid", load_scenario("T5"), PARAMS, write(tmp_path, FULL))
    assert isinstance(ctrl, AltitudeModeController)
    assert "NOT controlled" in capsys.readouterr().out


def test_partly_filled_position_gains_name_what_is_missing(tmp_path, capsys):
    path = write(tmp_path, FULL + POSITION.replace("tilt_max: 0.35", "tilt_max: null"))
    ctrl = make_controller("pid", load_scenario("T5"), PARAMS, path)
    assert isinstance(ctrl, AltitudeModeController)
    assert "position.tilt_max" in capsys.readouterr().out


def test_full_gains_build_the_full_cascade_on_t5(tmp_path):
    scenario = load_scenario("T5")
    ctrl = make_controller("pid", scenario, PARAMS, write(tmp_path, FULL + POSITION))
    assert isinstance(ctrl, PositionModeController)
    u = mixer(ctrl(0.0, scenario.initial_state(PARAMS)), PARAMS)
    assert u[2] > 0                  # T5 asks for x 0 -> 1 m: nose-down pitch torque
