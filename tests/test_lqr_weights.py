"""Step 6 tests: LQR weights file, Q and R, and the design tool."""

import numpy as np
import pytest

from quadsim.lqr_weights import load_lqr_weights, weight_matrices
from quadsim.params import load_vehicle
from tools import lqr_design


GOOD = """
state_limits:
  position: [0.2, 0.2, 0.2]
  velocity: [0.5, 0.5, 0.5]
  angles: [0.25, 0.25, 0.3]
  rates: [0.8, 0.8, 1.8]
rotor_speed_weight: 0.0
input_limit: 500.0
"""


def write(tmp_path, text):
    path = tmp_path / "weights.yaml"
    path.write_text(text, encoding="utf-8")
    return path


# --- loading ----------------------------------------------------------------------------

def test_committed_file_loads():
    w = load_lqr_weights()
    assert w["state_limits"].shape == (12,)
    assert np.all(w["state_limits"] > 0)
    assert w["input_limit"] > 0


def test_limits_come_out_in_state_order(tmp_path):
    w = load_lqr_weights(write(tmp_path, GOOD))
    np.testing.assert_array_equal(
        w["state_limits"], [0.2, 0.2, 0.2, 0.5, 0.5, 0.5, 0.25, 0.25, 0.3, 0.8, 0.8, 1.8])
    assert w["rotor_speed_weight"] == 0.0
    assert w["input_limit"] == 500.0


def test_group_with_wrong_length_is_refused(tmp_path):
    with pytest.raises(ValueError):
        load_lqr_weights(write(tmp_path, GOOD.replace("[0.5, 0.5, 0.5]", "[0.5, 0.5]")))


@pytest.mark.parametrize("old, new", [("[0.2, 0.2, 0.2]", "[0.2, 0.0, 0.2]"),
                                      ("input_limit: 500.0", "input_limit: -1.0"),
                                      ("rotor_speed_weight: 0.0", "rotor_speed_weight: -1.0")])
def test_bad_values_are_refused(tmp_path, old, new):
    with pytest.raises(ValueError):
        load_lqr_weights(write(tmp_path, GOOD.replace(old, new)))


# --- Q and R ----------------------------------------------------------------------------

def test_weight_matrices(tmp_path):
    Q, R = weight_matrices(load_lqr_weights(write(tmp_path, GOOD)))
    assert Q.shape == (16, 16) and R.shape == (4, 4)
    np.testing.assert_allclose(np.diag(Q)[:3], 1 / 0.2 ** 2)
    np.testing.assert_allclose(Q[8, 8], 1 / 0.3 ** 2)
    np.testing.assert_array_equal(Q[12:, 12:], np.zeros((4, 4)))
    np.testing.assert_array_equal(Q - np.diag(np.diag(Q)), np.zeros((16, 16)))
    np.testing.assert_allclose(R, np.eye(4) / 500.0 ** 2)


def test_rotor_weight_goes_on_the_rotor_block(tmp_path):
    Q, _ = weight_matrices(load_lqr_weights(write(tmp_path, GOOD.replace(
        "rotor_speed_weight: 0.0", "rotor_speed_weight: 2.0"))))
    np.testing.assert_allclose(Q[12:, 12:], 2.0 * np.eye(4))


# --- the design tool --------------------------------------------------------------------

@pytest.fixture(scope="module")
def committed_design():
    params = load_vehicle()
    return lqr_design.design(params, load_lqr_weights()), params


def test_design_shapes(committed_design):
    d, _ = committed_design
    n = d["A_design"].shape[0]           # 16, or 19 with LQI
    assert n in (16, 19)
    assert d["A"].shape == (16, 16) and d["B"].shape == (16, 4)
    assert d["K"].shape == (4, n) and d["P"].shape == (n, n)


def test_design_closed_loop_is_stable_with_motor_lag(committed_design):
    # The whole point of the 16-state design: the loop is stable and well damped with the lag.
    d, _ = committed_design
    poles = np.linalg.eigvals(d["A_design"] - d["B_design"] @ d["K"])
    assert poles.real.max() < 0
    assert np.min(-poles.real / np.abs(poles)) > 0.3


def test_trim_input_holds_hover(committed_design):
    d, params = committed_design
    from quadsim.plant import plant_derivative
    xdot = plant_derivative(0.0, d["x_trim"], d["omega_trim"], params)
    np.testing.assert_allclose(xdot, np.zeros(16), atol=1e-9)


def test_tool_saves_everything(tmp_path):
    out = tmp_path / "design.npz"
    lqr_design.main(["--out", str(out)])
    saved = np.load(out)
    for key in ("A", "B", "Q", "R", "K", "P", "x_trim", "omega_trim", "weights_file"):
        assert key in saved.files
    assert "input_limit" in str(saved["weights_file"])


# --- controller settings and the runner's --controller lqr --------------------------------

from quadsim.params import load_vehicle as _load_vehicle  # noqa: E402
from quadsim.scenarios import load_scenario  # noqa: E402
from tools.run_scenario import make_controller  # noqa: E402

SETTINGS = GOOD + """
controller:
  velocity_filter_tau: 0.0
  position_error_max: 0.3
"""


def test_controller_settings_default_to_none(tmp_path):
    w = load_lqr_weights(write(tmp_path, GOOD))
    assert w["velocity_filter_tau"] is None and w["position_error_max"] is None


def test_controller_settings_are_read(tmp_path):
    w = load_lqr_weights(write(tmp_path, SETTINGS))
    assert w["velocity_filter_tau"] == 0.0 and w["position_error_max"] == 0.3


@pytest.mark.parametrize("old, new", [("velocity_filter_tau: 0.0", "velocity_filter_tau: -0.1"),
                                      ("position_error_max: 0.3", "position_error_max: 0.0")])
def test_bad_controller_settings_are_refused(tmp_path, old, new):
    with pytest.raises(ValueError):
        load_lqr_weights(write(tmp_path, SETTINGS.replace(old, new)))


def test_runner_refuses_lqr_without_settings(tmp_path):
    with pytest.raises(ValueError, match="null"):
        make_controller("lqr", load_scenario("T5"), _load_vehicle(),
                        weights_path=write(tmp_path, GOOD))


@pytest.mark.parametrize("name", ["T1", "T2"])
def test_runner_refuses_lqr_on_roll_pitch_steps(tmp_path, name):
    with pytest.raises(ValueError, match="Amendment 2"):
        make_controller("lqr", load_scenario(name), _load_vehicle(),
                        weights_path=write(tmp_path, SETTINGS))


@pytest.mark.parametrize("name", ["T3", "T4", "T5"])
def test_runner_builds_lqr_that_holds_hover_at_the_start(tmp_path, name):
    params = _load_vehicle()
    scenario = load_scenario(name)
    ctrl = make_controller("lqr", scenario, params, weights_path=write(tmp_path, SETTINGS))
    x0 = scenario.initial_state(params)
    out = ctrl(0.0, x0)
    assert out.shape == (4,) and np.all(np.isfinite(out))
    if name == "T3":
        # yaw step only: position held, so the command is pure yaw (equal and opposite pairs)
        assert np.isclose(out.sum(), 4 * x0[12], rtol=1e-3)


# --- LQI entries ---------------------------------------------------------------------------

LQI = SETTINGS.replace("input_limit: 500.0", "integral_limits: [0.1, 0.2, 0.3]\ninput_limit: 500.0") \
              .replace("position_error_max: 0.3", "position_error_max: 0.3\n  integral_band: 0.2")


def test_integral_entries_default_to_none(tmp_path):
    w = load_lqr_weights(write(tmp_path, SETTINGS))
    assert w["integral_limits"] is None and w["integral_band"] is None
    Q, _ = weight_matrices(w)
    assert Q.shape == (16, 16)


def test_integral_entries_give_a_19_state_Q(tmp_path):
    w = load_lqr_weights(write(tmp_path, LQI))
    np.testing.assert_array_equal(w["integral_limits"], [0.1, 0.2, 0.3])
    assert w["integral_band"] == 0.2
    Q, _ = weight_matrices(w)
    assert Q.shape == (19, 19)
    np.testing.assert_allclose(np.diag(Q)[16:], 1 / np.array([0.1, 0.2, 0.3]) ** 2)
    np.testing.assert_array_equal(Q[12:16, 12:16], np.zeros((4, 4)))


@pytest.mark.parametrize("old, new", [("[0.1, 0.2, 0.3]", "[0.1, 0.2]"),
                                      ("[0.1, 0.2, 0.3]", "[0.1, 0.0, 0.3]"),
                                      ("integral_band: 0.2", "integral_band: 0.0")])
def test_bad_integral_entries_are_refused(tmp_path, old, new):
    with pytest.raises(ValueError):
        load_lqr_weights(write(tmp_path, LQI.replace(old, new)))


def test_design_tool_without_integrals_keeps_16_states(committed_design):
    d, _ = committed_design
    if load_lqr_weights()["integral_limits"] is None:
        assert d["K"].shape == (4, 16)
        np.testing.assert_array_equal(d["A_design"], d["A"])
