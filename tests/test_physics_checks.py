"""Step 1e: physics checks on the full model. The experiments are in
tools/step1_checks.py; measured values are logged in results.md, Part B.

These take ~10 s in total (the tumble runs 3 x 25 s of simulated time).
"""

import pytest

from quadsim.params import load_vehicle, without_drag
from tools import step1_checks as checks


@pytest.fixture(scope="module")
def params():
    return load_vehicle()


def test_free_fall_matches_formula(params):
    z_err, vz_err = checks.check_free_fall(without_drag(params))    # drag-free formula
    assert z_err < 1e-9      # metres
    assert vz_err < 1e-9     # m/s


def test_single_axis_torque_matches_tau_over_I(params):
    for rel_err in checks.check_single_axis_torque(params):
        assert rel_err < 1e-9


def test_torque_free_conserves_momentum_and_energy(params):
    L_drift, E_drift = checks.check_torque_free_conservation(params)
    assert L_drift < 1e-9
    assert E_drift < 1e-9


def test_intermediate_axis_tumbles_others_do_not(params):
    result = checks.check_intermediate_axis(params)
    # Spin about y (the middle inertia) flips over; spins about x and z stay put.
    assert result["y"]["flip_time"] is not None
    assert result["y"]["min_rate"] < -9.0          # fully reversed, not just wobbling
    assert result["x"]["min_rate"] > 9.0
    assert result["z"]["min_rate"] > 9.0


def test_rk4_agrees_with_solve_ivp(params):
    assert checks.check_rk4_vs_solve_ivp(params) < 1e-9


def test_rk4_is_fourth_order_on_the_quadrotor(params):
    _, ratios = checks.check_convergence(params)
    for ratio in ratios:
        assert 14 < ratio < 18, f"ratios {ratios}, expected about 16"
