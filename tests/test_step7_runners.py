"""Tests for the step 7 runners: the freeze check (tools/freeze.py), the E1-E4 evaluation
runner (tools/evaluate.py) and the Monte Carlo runner (tools/monte_carlo.py).

None of these tests looks at an evaluation result. The scoring is checked on made-up arrays
with known answers, and the Monte Carlo plumbing on 0.2 s runs with seed 5 (a tuning seed,
not one of the evaluation seeds 1000-1299), whose outcome is not checked.
"""

import dataclasses
import math
import re

import numpy as np
import pytest

import tools.monte_carlo as mc
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.scenarios import load_scenario
from tools.evaluate import comparison_table, row, saturated_pct, score
from tools.freeze import FROZEN, ROOT, check_freeze, file_hash
from tools.run_scenario import make_plant, run

PARAMS = load_vehicle()


# --- freeze check -------------------------------------------------------------------------

def test_frozen_hashes_match_results_md_d0():
    text = (ROOT / "results.md").read_text(encoding="utf-8")
    d0 = text.split("### D0.")[1].split("\n## ")[0]
    table = dict(re.findall(r"\| `([^`]+)` \| `([0-9a-f]{64})` \|", d0))
    assert table == FROZEN


def test_frozen_files_are_unchanged():
    check_freeze()          # raises if a frozen controller file was edited


def test_text_hash_ignores_line_endings_binary_does_not(tmp_path):
    (tmp_path / "a.yaml").write_bytes(b"k: 1\r\nj: 2\r\n")
    (tmp_path / "b.yaml").write_bytes(b"k: 1\nj: 2\n")
    assert file_hash(tmp_path / "a.yaml") == file_hash(tmp_path / "b.yaml")
    (tmp_path / "a.npz").write_bytes(b"k: 1\r\nj: 2\r\n")
    (tmp_path / "b.npz").write_bytes(b"k: 1\nj: 2\n")
    assert file_hash(tmp_path / "a.npz") != file_hash(tmp_path / "b.npz")


def test_check_freeze_refuses_a_changed_file(tmp_path):
    (tmp_path / "config").mkdir()
    (tmp_path / "config" / "g.yaml").write_text("kp: 1.0\n")
    frozen = {"config/g.yaml": file_hash(tmp_path / "config" / "g.yaml")}
    check_freeze(tmp_path, frozen)
    (tmp_path / "config" / "g.yaml").write_text("kp: 1.1\n")
    with pytest.raises(RuntimeError, match="g.yaml"):
        check_freeze(tmp_path, frozen)


def test_check_freeze_refuses_a_missing_file(tmp_path):
    with pytest.raises(RuntimeError):
        check_freeze(tmp_path, {"config/none.yaml": "0" * 64})


# --- evaluation scoring (made-up runs) ----------------------------------------------------

def fake_run(name, positions_fn, yaw_fn=None, n=None):
    """times, states, commands (hover trim, unsaturated), refs for scenario `name`, with the
    position (and yaw) at each time given by the functions."""
    scenario = load_scenario(name)
    n = n or round(scenario.duration / 0.001) + 1
    times = np.arange(n) * 0.001
    states = np.zeros((n, 16))
    refs = np.zeros((n, 6))
    for i, t in enumerate(times):
        sp = scenario.reference(t)
        refs[i, 0:3] = sp.position
        refs[i, 5] = sp.yaw
        states[i, 0:3] = positions_fn(t, sp.position)
        states[i, 8] = yaw_fn(t, sp.yaw) if yaw_fn else sp.yaw
    _, omega_trim = hover_trim(PARAMS, np.array([0.0, 0.0, 1.0]))
    commands = np.tile(omega_trim, (n, 1))
    return scenario, times, states, commands, refs


def by_metric(rows):
    return {r["metric"]: r for r in rows}


def test_e1_rows_and_tracking_pass():
    # 5 cm behind the reference in x everywhere: RMS 0.05, max 0.05, no saturation.
    rows = by_metric(score(*fake_run("E1", lambda t, p: p - [0.05, 0, 0]), PARAMS))
    assert list(rows) == ["RMS tracking error", "max tracking error",
                          "time any rotor saturated"]
    assert rows["RMS tracking error"]["value"] == pytest.approx(0.05)
    assert all(r["pass"] for r in rows.values())


def test_e2_max_tracking_error_fails_above_limit():
    # 0.3 m off for t in [5, 5.5) s only: max 0.3 > 0.25 fails; RMS = 0.3 sqrt(0.5/20) = 0.047.
    def pos(t, p):
        return p + ([0.3, 0, 0] if 5.0 <= t < 5.5 else [0, 0, 0])
    rows = by_metric(score(*fake_run("E2", pos), PARAMS))
    assert rows["max tracking error"]["value"] == pytest.approx(0.3)
    assert rows["max tracking error"]["pass"] is False
    assert rows["RMS tracking error"]["value"] == pytest.approx(0.3 * math.sqrt(0.5 / 20),
                                                                rel=1e-2)
    assert rows["RMS tracking error"]["pass"] is True


def test_e3a_uses_onset_2s_and_scores_recovery():
    # 0.15 m off from 2 s until 4 s (last outside sample 3.999 s): recovery 4.0 - 2.0 = 2 s.
    # A 0.5 m excursion before onset is ignored.
    def pos(t, p):
        if t < 1.0:
            return p + [0.5, 0, 0]
        return p + ([0.15, 0, 0] if 2.0 <= t < 4.0 else [0, 0, 0])
    rows = by_metric(score(*fake_run("E3a", pos), PARAMS))
    assert rows["peak position deviation"]["value"] == pytest.approx(0.15)
    assert rows["recovery time to 5 cm"]["value"] == pytest.approx(2.0)
    assert all(r["pass"] for r in rows.values())


def test_e3a_never_recovering_fails():
    rows = by_metric(score(*fake_run("E3a", lambda t, p: p + ([0.1, 0, 0] if t >= 2 else 0)),
                           PARAMS))
    assert math.isnan(rows["recovery time to 5 cm"]["value"])
    assert rows["recovery time to 5 cm"]["pass"] is False


def test_e3b_has_no_recovery_row_and_uses_whole_run():
    rows = by_metric(score(*fake_run("E3b", lambda t, p: p + ([0.25, 0, 0] if t < 0.1 else 0)),
                           PARAMS))
    assert "recovery time to 5 cm" not in rows
    assert rows["peak position deviation"]["value"] == pytest.approx(0.25)
    assert rows["peak position deviation"]["pass"] is False


def test_e4_perfect_step_passes_every_row():
    # The vehicle jumps exactly onto the setpoint at the step (t = 1 s): settling 0, overshoot
    # 0, ss error 0 on x, z and yaw.
    rows = score(*fake_run("E4", lambda t, p: p), PARAMS)
    names = [r["metric"] for r in rows]
    assert names == ["x settling time", "x overshoot", "x steady-state error",
                     "z settling time", "z overshoot", "z steady-state error",
                     "yaw settling time", "yaw overshoot", "time any rotor saturated"]
    assert all(r["pass"] for r in rows)
    assert all(r["value"] == pytest.approx(0.0) for r in rows)


def test_e4_uses_the_position_row_for_z_not_the_altitude_row():
    # A 12 % z overshoot passes the position row (<= 15 %) but would fail
    # the altitude row (<= 10 %). A3 says E4 uses the position row for x and z.
    def pos(t, p):
        if t < 1.0:
            return p
        out = p.copy()
        out[2] = 2.0 + (0.12 if 1.5 <= t < 1.6 else 0.0)
        return out
    rows = by_metric(score(*fake_run("E4", pos), PARAMS))
    assert rows["z overshoot"]["value"] == pytest.approx(12.0)
    assert rows["z overshoot"]["limit"] == pytest.approx(15.0)
    assert rows["z overshoot"]["pass"] is True


def test_e4_slow_yaw_fails_attitude_settling():
    # Yaw reaches 45 deg only 2 s after the step: settling > 1.0 s fails.
    def yaw(t, sp):
        return 0.0 if t < 3.0 else sp
    rows = by_metric(score(*fake_run("E4", lambda t, p: p, yaw), PARAMS))
    assert rows["yaw settling time"]["pass"] is False
    assert rows["yaw settling time"]["value"] == pytest.approx(2.0)


def test_saturation_percentage():
    commands = np.full((10, 4), 2000.0)
    commands[:3, 1] = PARAMS.omega_max
    commands[3, 2] = PARAMS.omega_min
    assert saturated_pct(commands, PARAMS) == pytest.approx(40.0)


def test_row_nan_fails_and_scales_for_display():
    assert row("x", math.nan, "s", 1.0)["pass"] is False
    r = row("ss", 0.015, "cm", 0.02, scale=100.0)
    assert r["value"] == pytest.approx(1.5) and r["limit"] == pytest.approx(2.0) and r["pass"]


def test_comparison_table_counts_scenarios():
    good = [row("m", 0.1, "m", 0.2)]
    bad = [row("m", 0.3, "m", 0.2)]
    table = comparison_table({"pid": {"E1": good, "E2": good}, "lqr": {"E1": good, "E2": bad}})
    assert "| E2 | m | ≤ 0.2 m | 0.1 m ✓ | 0.3 m ✗ |" in table
    assert "**2 of 2 scenarios pass**" in table and "**1 of 2 scenarios pass**" in table


def test_evaluate_needs_the_evaluation_flag():
    from tools.evaluate import main
    with pytest.raises(SystemExit):
        main([])


# --- Monte Carlo --------------------------------------------------------------------------

def test_e5_scenario_matches_a4():
    s = load_scenario("E5")
    assert s.suite == "monte_carlo" and s.duration == 10.0 and s.mode == "position"
    assert np.allclose(s.reference(2.999).position, [0, 0, 1]) and s.reference(2.999).yaw == 0
    assert np.allclose(s.reference(3.0).position, mc.TARGET)
    assert s.reference(3.0).yaw == pytest.approx(math.radians(45.0))
    assert s.effects == "all"
    assert s.wind == {"kind": "random", "sigma": 1.0, "time_constant": 1.0}
    assert mc.SEEDS[0] == 1000 and mc.SEEDS[-1] == 1299 and len(mc.SEEDS) == 300


def test_e5_cannot_be_run_as_a_single_scenario():
    with pytest.raises(PermissionError, match="monte_carlo"):
        run("E5", controller="pid", evaluation=True, save=False)


def test_initial_offset_in_range_deterministic_and_per_seed():
    p1, a1 = mc.initial_offset(5)
    p2, a2 = mc.initial_offset(5)
    assert np.array_equal(p1, p2) and np.array_equal(a1, a2)
    assert not np.array_equal(p1, mc.initial_offset(6)[0])
    for seed in range(1, 50):
        p, a = mc.initial_offset(seed)
        assert np.all(np.abs(p) <= 0.5) and np.all(np.abs(a) <= math.radians(10.0))


def test_initial_offset_stream_is_separate_from_the_mismatch_stream():
    # Child 3 (offset) and child 2 (mismatch) of the same seed give different draws.
    first_mismatch = np.random.default_rng(np.random.SeedSequence(5).spawn(3)[2]).uniform()
    first_offset = np.random.default_rng(np.random.SeedSequence(5).spawn(4)[3]).uniform()
    assert first_mismatch != first_offset


def test_random_plant_is_the_step5_mismatch_draw():
    scenario = load_scenario("T4")
    plant_a, _ = make_plant(scenario, PARAMS, "random", 5)
    plant_b, factors = mc.random_plant(PARAMS, 5)
    for field in dataclasses.fields(plant_a):         # arrays inside, so compare per field
        assert np.array_equal(getattr(plant_a, field.name), getattr(plant_b, field.name))
    assert plant_b.mass == pytest.approx(PARAMS.mass * factors["mass"])


def test_initial_state_offset_at_rest_rotors_at_plant_trim():
    scenario = load_scenario("E5")
    plant, _ = mc.random_plant(PARAMS, 5)
    p, a = mc.initial_offset(5)
    x0 = mc.initial_state(scenario, plant, 5)
    assert np.allclose(x0[0:3], np.array([0, 0, 1]) + p)
    assert np.allclose(x0[6:9], a)
    assert np.allclose(x0[3:6], 0) and np.allclose(x0[9:12], 0)
    assert np.allclose(x0[12:16], hover_trim(plant, np.array([0, 0, 1.0]))[1])


@pytest.mark.parametrize("controller", ["pid", "lqr"])
def test_one_run_short_is_deterministic_and_logs_the_draws(controller):
    a = mc.one_run(controller, 5, duration=0.2)
    b = mc.one_run(controller, 5, duration=0.2)
    assert a == b
    assert isinstance(a["success"], bool) and a["error"] == ""
    p, ang = mc.initial_offset(5)
    assert a["dx"] == pytest.approx(p[0]) and a["yaw0_deg"] == pytest.approx(math.degrees(ang[2]))
    assert a["mass"] == pytest.approx(mc.random_plant(PARAMS, 5)[1]["mass"])


def test_pid_and_lqr_get_the_same_draws_for_a_seed():
    a = mc.one_run("pid", 5, duration=0.1)
    b = mc.one_run("lqr", 5, duration=0.1)
    draws = ["dx", "dy", "dz", "roll0_deg", "pitch0_deg", "yaw0_deg", "mass", "Ixx", "Iyy",
             "Izz", "k_T", "k_Q", "tau"]
    assert [a[k] for k in draws] == [b[k] for k in draws]


def test_one_run_error_is_a_logged_failure(monkeypatch):
    def broken(*args, **kwargs):
        raise FloatingPointError("blew up")
    monkeypatch.setattr(mc, "simulate", broken)
    out = mc.one_run("pid", 5, duration=0.1)
    assert out["success"] is False and "blew up" in out["error"]


def test_one_run_nan_states_are_a_failure(monkeypatch):
    def nan_sim(x0, ctrl, plant, duration, **kwargs):
        n = round(duration / 0.001) + 1
        states = np.full((n, 16), np.nan)
        return np.arange(n) * 0.001, states, np.full((n - 1, 4), 2000.0)
    monkeypatch.setattr(mc, "simulate", nan_sim)
    out = mc.one_run("lqr", 5, duration=0.1)
    assert out["success"] is False and out["error"] == ""


def test_run_all_same_result_with_workers():
    serial = mc.run_all("pid", seeds=(5, 6), workers=1, duration=0.05)
    parallel = mc.run_all("pid", seeds=(5, 6), workers=2, duration=0.05)
    assert serial == parallel
    assert [line["seed"] for line in serial] == [5, 6]


def lines(successes, n):
    return [{"seed": 1000 + i, "success": i < successes, "error": ""} for i in range(n)]


def test_summarise_rate_wilson_and_pass_threshold():
    s = mc.summarise(lines(297, 300))
    assert s["successes"] == 297 and s["rate"] == pytest.approx(0.99)
    assert s["wilson_low"] == pytest.approx(0.971016, abs=1e-6)
    assert s["failed_seeds"] == [1297, 1298, 1299]
    assert s["rule_of_three_failure_rate_max"] is None
    assert mc.summarise(lines(285, 300))["pass"] is True        # exactly 95 %
    assert mc.summarise(lines(284, 300))["pass"] is False


def test_summarise_rule_of_three_when_no_failures():
    s = mc.summarise(lines(300, 300))
    assert s["rule_of_three_failure_rate_max"] == pytest.approx(0.01)
    assert "rule of three: failure rate < 1.0 %" in mc.summary_table({"pid": s})


def test_paired_counts():
    a = [{"seed": s, "success": ok} for s, ok in [(1, True), (2, True), (3, False), (4, False)]]
    b = [{"seed": s, "success": ok} for s, ok in [(1, True), (2, False), (3, True), (4, False)]]
    assert mc.paired_counts(a, b) == {"both succeed": 1, "only first succeeds": 1,
                                      "only second succeeds": 1, "both fail": 1}


def test_monte_carlo_needs_the_evaluation_flag():
    with pytest.raises(SystemExit):
        mc.main([])


# --- control effort (descriptive, tools/control_effort.py) --------------------------------

def test_control_effort_on_made_up_commands():
    from tools.control_effort import effort
    trim = np.full(4, 2000.0)
    # Control steps: trim + 10, trim - 10, trim + 10 (each held two physics steps).
    cmd = np.repeat(np.array([[2010.0] * 4, [1990.0] * 4, [2010.0] * 4]), 2, axis=0)
    out = effort(cmd, trim)
    assert out["rms_deviation"] == pytest.approx(10.0)
    assert out["rms_deviation_pct"] == pytest.approx(0.5)
    assert out["rms_activity"] == pytest.approx(20.0)      # every change is +-20


def test_control_effort_refuses_commands_not_held_two_steps():
    from tools.control_effort import effort
    with pytest.raises(ValueError):
        effort(np.arange(8.0).reshape(2, 4), np.zeros(4))
