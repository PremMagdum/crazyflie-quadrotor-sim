"""Tests for the step 5f sweep tool (tools/step5_sweep.py): the grids match results.md C5."""

import numpy as np

from tools.step5_sweep import (first_look_cases, gate_cases, markdown_table, run_case,
                               settings_text)


def test_first_look_grid_matches_c5():
    cases = first_look_cases()
    assert len(cases) == 42
    groups = [g for g, _, _ in cases]
    assert groups.count("baseline") == 5
    assert groups.count("noise") == 15
    assert groups.count("step gust") == 2
    assert groups.count("random gust") == 6
    assert groups.count("mismatch") == 14
    # one effect at a time: no case turns on two kinds of effect
    for _, _, o in cases:
        kinds = [o.get("effects") == "all", "wind" in o, "mismatch" in o]
        assert sum(kinds) <= 1


def test_gate_grid_matches_c5():
    cases = gate_cases()
    assert len(cases) == 50
    assert sorted({s for _, s, _ in cases}) == ["T1", "T2", "T3", "T4", "T5"]
    for _, _, o in cases:
        assert o["effects"] == "all" and o["wind"] == "random" and o["mismatch"] == "random"
        assert o["seed"] in range(1, 11)


def test_every_seed_is_a_tuning_seed():
    for _, _, o in first_look_cases() + gate_cases():
        assert o.get("seed", 1) in range(1, 100)


def test_settings_text():
    assert settings_text({}) == "none"
    assert settings_text({"effects": "all", "wind": "random", "mismatch": "random",
                          "seed": 3}) == "noise, wind random, mismatch random, seed 3"


def test_markdown_table_marks_unstable_rows():
    row = {"group": "g", "scenario": "T4", "settings": "none", "stable": False,
           "max_tilt_deg": 50.0, "min_z": 0.5, "final_position_error": 0.1,
           "final_angle_error_deg": 1.0, "steps": "z: ...", "saturated_pct": 0.0}
    table = markdown_table([row, {**row, "stable": True}])
    lines = table.splitlines()
    assert len(lines) == 4
    assert "**NO**" in lines[2] and "| yes |" in lines[3]


def test_run_case_baseline_t4_row():
    row = run_case("baseline", "T4", {})
    assert row["stable"] is True
    assert row["scenario"] == "T4" and row["settings"] == "none"
    # with the step-5f gains in config/pid_gains.yaml (I-PD, results.md C5): 1.898 s.
    # (Step 4 PD: 1.252 s without drag, 1.419 s with drag.)
    assert row["steps"].startswith("z: 1.898 s")
    assert row["saturated_pct"] == 0.0
    assert np.isfinite(row["max_tilt_deg"])


# --- step 6: the LQR grids (results.md C6) -------------------------------------------------

from quadsim.scenarios import load_scenario  # noqa: E402
from tools.step5_sweep import lqr_stable  # noqa: E402


def test_lqr_first_look_grid_matches_c6():
    cases = first_look_cases("lqr")
    assert len(cases) == 34
    assert "T1" not in {s for _, s, _ in cases} and "T2" not in {s for _, s, _ in cases}
    groups = [g for g, _, _ in cases]
    assert groups.count("baseline") == 3 and groups.count("noise") == 9
    assert groups.count("step gust") == 2 and groups.count("random gust") == 6
    assert groups.count("mismatch") == 14


def test_lqr_gate_grid_matches_c6():
    cases = gate_cases("lqr")
    assert len(cases) == 30
    assert sorted({s for _, s, _ in cases}) == ["T3", "T4", "T5"]
    for _, _, o in cases:
        assert o["effects"] == "all" and o["wind"] == "random" and o["mismatch"] == "random"
        assert o["seed"] in range(1, 11)


def test_pid_grids_are_unchanged_by_default():
    assert first_look_cases() == first_look_cases("pid")
    assert gate_cases() == gate_cases("pid")


def test_lqr_rule_adds_the_angle_condition_on_t3_only():
    ok, bad_angle = {"stable": True}, {"final_angle_error": np.deg2rad(20.0)}
    good_angle = {"final_angle_error": np.deg2rad(5.0)}
    assert lqr_stable(ok, good_angle, load_scenario("T3")) is True
    assert lqr_stable(ok, bad_angle, load_scenario("T3")) is False
    assert lqr_stable(ok, bad_angle, load_scenario("T4")) is True      # position rule only
    assert lqr_stable({"stable": False}, good_angle, load_scenario("T4")) is False


def test_run_case_lqr_baseline_t3_row():
    row = run_case("baseline", "T3", {}, controller="lqr")
    assert row["stable"] is True
    assert row["steps"].startswith("yaw: 0.733 s")      # results.md C6, LQI weights
    assert row["saturated_pct"] == 0.0
