"""Tests for the step 8 MATLAB exchange glue (tools/matlab_io.py) and the lqr_gain hook in
tools/run_scenario.py. No MATLAB needed: a "MATLAB" gain file is faked with scipy.io.savemat."""

import numpy as np
import pytest
from scipy.io import loadmat, savemat

from tools import matlab_io
from tools.matlab_io import (STATE_NAMES, closed_loop_poles, compare_gains, export,
                             load_matlab_gain)


@pytest.fixture(scope="module")
def design():
    return dict(np.load(matlab_io.DESIGN_FILE))


@pytest.fixture(scope="module")
def problem(design, tmp_path_factory):
    path = export(out=tmp_path_factory.mktemp("mat") / "lqr_problem.mat")
    return loadmat(path)


def test_export_round_trip_keeps_every_matrix_exactly(design, problem):
    for mat_name, npz_name in [("A", "A_design"), ("B", "B_design"), ("Q", "Q"), ("R", "R"),
                               ("K_python", "K"), ("A_plant", "A"), ("B_plant", "B")]:
        assert np.array_equal(problem[mat_name], design[npz_name]), mat_name


def test_export_shapes_are_what_matlab_expects(problem):
    assert problem["A"].shape == (19, 19)
    assert problem["B"].shape == (19, 4)
    assert problem["Q"].shape == (19, 19)
    assert problem["R"].shape == (4, 4)
    assert problem["J"].shape == (4, 4)
    assert problem["x_trim"].shape == (16, 1)           # column vectors, as in MATLAB
    assert problem["omega_trim"].shape == (4, 1)
    assert problem["poles_python"].shape == (19, 1)


def test_export_state_names_in_state_order(problem):
    names = [str(np.squeeze(n)) for n in np.ravel(problem["state_names"])]
    assert names == STATE_NAMES


def test_exported_poles_are_the_closed_loop_poles(design, problem):
    expected = closed_loop_poles(design["A_design"], design["B_design"], design["K"])
    assert np.allclose(problem["poles_python"].ravel(), expected)
    assert np.all(expected.real < 0)


def test_load_matlab_gain_reads_K(design, tmp_path):
    path = tmp_path / "lqr_gain.mat"
    savemat(path, {"K": design["K"], "poles": np.zeros((19, 1))})
    assert np.array_equal(load_matlab_gain(path), design["K"])


def test_load_matlab_gain_rejects_missing_K_and_wrong_shape(tmp_path):
    no_k = tmp_path / "no_k.mat"
    savemat(no_k, {"Kmatlab": np.zeros((4, 19))})
    with pytest.raises(KeyError, match="no variable K"):
        load_matlab_gain(no_k)
    wrong = tmp_path / "wrong.mat"
    savemat(wrong, {"K": np.zeros((19, 4))})            # transposed by mistake
    with pytest.raises(ValueError, match="shape"):
        load_matlab_gain(wrong)


def test_compare_identical_gains_is_zero(design):
    c = compare_gains(design["K"], design["K"], design["A_design"], design["B_design"])
    assert c["max_abs"] == 0.0 and c["max_rel"] == 0.0 and c["pole_gap"] == 0.0


def test_compare_finds_a_planted_difference(design):
    K = design["K"]
    K_m = K.copy()
    K_m[2, 7] += 1e-6
    c = compare_gains(K_m, K, design["A_design"], design["B_design"])
    assert c["max_abs"] == pytest.approx(1e-6, rel=1e-6)
    assert c["max_abs_at"] == (2, 7)
    assert c["max_rel"] == pytest.approx(1e-6 / np.abs(K).max(), rel=1e-6)
    assert 0 < c["pole_gap"] < 1e-3


def test_print_comparison_applies_the_tolerance(design, capsys):
    K = design["K"]
    c = compare_gains(K * (1 + 1e-9), K, design["A_design"], design["B_design"])
    assert matlab_io.print_comparison(c, tolerance=1e-6) is True
    assert matlab_io.print_comparison(c, tolerance=1e-12) is False
    assert "FAIL" in capsys.readouterr().out


def test_crosscheck_refuses_without_evaluation_flag(design, tmp_path):
    path = tmp_path / "lqr_gain.mat"
    savemat(path, {"K": design["K"]})
    assert matlab_io.main(["crosscheck", "--gain", str(path)]) == 2


def test_make_lqr_uses_the_given_gain_and_checks_its_shape(design):
    from quadsim.params import load_vehicle
    from quadsim.scenarios import load_scenario
    from tools.run_scenario import DEFAULT_WEIGHTS_FILE, make_lqr

    params, scenario = load_vehicle(), load_scenario("T4")
    with pytest.raises(ValueError, match="shape"):
        make_lqr(scenario, params, DEFAULT_WEIGHTS_FILE, lqr_gain=np.zeros((4, 16)))
    ctrl = make_lqr(scenario, params, DEFAULT_WEIGHTS_FILE, lqr_gain=np.zeros((4, 19)))
    x0 = scenario.initial_state(params)
    # zero gain: the command is the hover trim, whatever the state
    assert np.allclose(ctrl(0.0, x0), design["omega_trim"])


def test_run_with_the_python_gain_is_bit_identical(design):
    from tools.run_scenario import run

    _, x_a, u_a, _ = run("T4", controller="lqr", save=False)
    _, x_b, u_b, _ = run("T4", controller="lqr", save=False, lqr_gain=design["K"].copy())
    assert np.array_equal(x_a, x_b) and np.array_equal(u_a, u_b)


def test_same_3sf_rule():
    assert matlab_io.same_3sf(0.149, 0.1490000001)
    assert matlab_io.same_3sf(2.93, 2.930000004)
    assert not matlab_io.same_3sf(0.149, 0.150)
    assert matlab_io.same_3sf(0.0, 0.0)


def test_print_crosscheck_verdict(capsys):
    good = {"position": 0.0, "attitude": 0.0, "command": 0.0, "metric": 0.0,
            "same_verdicts": True, "same_3sf": True, "bit_identical": False}
    assert matlab_io.print_crosscheck({"E1": good}) is True
    assert matlab_io.print_crosscheck({"E1": good, "E2": dict(good, same_3sf=False)}) is False
    assert "FAIL" in capsys.readouterr().out
