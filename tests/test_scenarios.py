"""Step 3b tests: the scenario file and the references it produces.

The suite checks compare config/scenarios.yaml with the frozen pre-registration in
results.md Part A (A1, A2). If one of them fails, the YAML has drifted from results.md:
fix the YAML, never the frozen table.
"""

import numpy as np
import pytest

from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.scenarios import figure8_position, load_all, load_scenario, waypoint_position

DEG = np.pi / 180


@pytest.fixture
def params():
    return load_vehicle()


def test_every_scenario_loads_and_has_its_suite():
    scenarios = load_all()
    assert [n for n, s in scenarios.items() if s.suite == "tuning_suite"] == \
        ["T1", "T2", "T3", "T4", "T5"]
    assert [n for n, s in scenarios.items() if s.suite == "evaluation_suite"] == \
        ["E1", "E2", "E3a", "E3b", "E4"]
    for sc in scenarios.values():
        assert sc.mode in ("position", "attitude")
        assert sc.duration > 0


# --- the YAML matches results.md A1 / A2 -----------------------------------------------------

@pytest.mark.parametrize("name, duration, mode", [
    ("T1", 5.0, "attitude"), ("T2", 5.0, "attitude"), ("T3", 5.0, "attitude"),
    ("T4", 5.0, "position"), ("T5", 5.0, "position"),
    ("E1", 18.0, "position"), ("E2", 20.0, "position"), ("E3a", 10.0, "position"),
    ("E3b", 30.0, "position"), ("E4", 8.0, "position"),
])
def test_duration_and_mode_match_results_md(name, duration, mode):
    sc = load_scenario(name)
    assert sc.duration == duration
    assert sc.mode == mode
    np.testing.assert_array_equal(sc.start_position, [0.0, 0.0, 1.0])   # "hover" (A0)
    np.testing.assert_array_equal(sc.start_attitude, [0.0, 0.0, 0.0])


def test_tuning_steps_match_results_md():
    # A1: step at t = 0, everything else held at hover
    assert load_scenario("T1").reference(0.0).roll == pytest.approx(10 * DEG)
    assert load_scenario("T2").reference(0.0).pitch == pytest.approx(10 * DEG)
    assert load_scenario("T3").reference(0.0).yaw == pytest.approx(30 * DEG)
    np.testing.assert_array_equal(load_scenario("T4").reference(0.0).position, [0, 0, 2])
    np.testing.assert_array_equal(load_scenario("T5").reference(0.0).position, [1, 0, 1])
    for name in ["T1", "T2", "T3", "T4", "T5"]:
        assert load_scenario(name).effects == "none"     # step 4 runs them with none


def test_evaluation_seeds_effects_and_wind_match_results_md():
    expected_seeds = {"E1": 501, "E2": 502, "E3a": 503, "E3b": 504, "E4": 505}
    for name, seed in expected_seeds.items():
        sc = load_scenario(name)
        assert sc.seed == seed
        assert sc.effects == "all"
    e3a = load_scenario("E3a").wind
    assert e3a["kind"] == "step" and e3a["start"] == 2.0 and e3a["velocity"] == [2.0, 0.0, 0.0]
    e3b = load_scenario("E3b").wind
    assert e3b["kind"] == "random" and e3b["sigma"] == 1.0 and e3b["time_constant"] == 1.0
    for name in ["E1", "E2", "E4"]:
        assert load_scenario(name).wind is None


def test_e1_waypoint_square_timing():
    # A2: after 2 s, 0.5 m/s along each 1 m side (2 s), then hold 2 s at each corner.
    sc = load_scenario("E1")
    expected = [
        (0.0, [0, 0, 1]), (2.0, [0, 0, 1]),            # waiting to start
        (3.0, [0.5, 0, 1]),                            # half-way along the first side
        (4.0, [1, 0, 1]), (5.9, [1, 0, 1]),            # holding at the first corner
        (7.0, [1, 0.5, 1]), (8.0, [1, 1, 1]),
        (11.0, [0.5, 1, 1]), (12.0, [0, 1, 1]),
        (15.0, [0, 0.5, 1]), (16.0, [0, 0, 1]), (18.0, [0, 0, 1]),   # back home, holding
    ]
    for t, position in expected:
        np.testing.assert_allclose(sc.reference(t).position, position, atol=1e-12,
                                   err_msg=f"t = {t}")
    assert sc.reference(10.0).yaw == 0.0


def test_e2_figure8_formula():
    sc = load_scenario("E2")
    for t in [0.0, 1.3, 2.5, 7.0, 12.4, 20.0]:
        expected = [1.0 * np.sin(2 * np.pi * t / 10), 0.5 * np.sin(4 * np.pi * t / 10), 1.0]
        np.testing.assert_allclose(sc.reference(t).position, expected, atol=1e-12)


def test_e4_combined_step_at_one_second():
    sc = load_scenario("E4")
    before, after = sc.reference(0.999), sc.reference(1.0)
    np.testing.assert_array_equal(before.position, [0, 0, 1])
    assert before.yaw == 0.0
    np.testing.assert_array_equal(after.position, [1, 0, 2])
    assert after.yaw == pytest.approx(45 * DEG)


# --- initial state and the generators on their own --------------------------------------------

def test_initial_state_is_trim_with_start_attitude(params):
    x_trim, _ = hover_trim(params)
    np.testing.assert_array_equal(load_scenario("check_hover").initial_state(params), x_trim)
    x_tilt = load_scenario("check_tilt").initial_state(params)
    assert x_tilt[6] == pytest.approx(1 * DEG)
    np.testing.assert_array_equal(np.delete(x_tilt, 6), np.delete(x_trim, 6))


def test_reference_does_not_share_arrays_between_calls():
    # Changing one returned setpoint must not change the scenario or later setpoints.
    sc = load_scenario("check_hover")
    sp = sc.reference(0.0)
    sp.position[0] = 99.0
    assert sc.reference(0.0).position[0] == 0.0
    path = {"kind": "waypoints", "start": 0.0, "speed": 1.0, "hold": 0.0,
            "points": [[0, 0, 0], [1, 0, 0]]}
    p = waypoint_position(5.0, path)
    p[0] = 99.0
    assert waypoint_position(5.0, path)[0] == 1.0


def test_waypoint_diagonal_leg_uses_its_length():
    path = {"kind": "waypoints", "start": 0.0, "speed": 1.0, "hold": 0.0,
            "points": [[0, 0, 0], [3, 4, 0]]}             # 5 m long: 5 s at 1 m/s
    np.testing.assert_allclose(waypoint_position(2.5, path), [1.5, 2.0, 0.0])
    np.testing.assert_allclose(waypoint_position(5.0, path), [3.0, 4.0, 0.0])


def test_figure8_crosses_the_centre_every_half_period():
    path = {"x_amplitude": 1.0, "y_amplitude": 0.5, "period": 10.0, "z": 1.0}
    for t in [0.0, 5.0, 10.0]:
        np.testing.assert_allclose(figure8_position(t, path), [0, 0, 1], atol=1e-12)


def test_unknown_scenario_name_lists_the_choices():
    with pytest.raises(KeyError, match="T4"):
        load_scenario("T99")
