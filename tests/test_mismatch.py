"""Step 5e tests: parameter mismatch (quadsim/mismatch.py) and a mismatched plant in the runner."""

from dataclasses import fields

import numpy as np
import pytest

from quadsim.mismatch import MismatchSpread, random_mismatch, scaled_params
from quadsim.params import VehicleParams, load_vehicle
from tools.run_scenario import run

PARAMS = load_vehicle()
VARIED = {"mass", "inertia", "k_thrust", "k_torque", "motor_time_constant"}


def unchanged_fields_equal(a: VehicleParams, b: VehicleParams):
    for f in fields(VehicleParams):
        if f.name not in VARIED:
            assert np.array_equal(np.asarray(getattr(a, f.name)),
                                  np.asarray(getattr(b, f.name))), f.name


# --- scaled_params -----------------------------------------------------------------------

def test_scaled_params_all_ones_is_a_copy_of_the_same_values():
    s = scaled_params(PARAMS)
    assert isinstance(s, VehicleParams)
    for f in fields(VehicleParams):
        assert np.array_equal(np.asarray(getattr(s, f.name)), np.asarray(getattr(PARAMS, f.name)))


def test_scaled_params_scales_each_field():
    s = scaled_params(PARAMS, mass=1.2, inertia=(0.8, 1.1, 1.3), k_thrust=0.9, k_torque=1.05,
                      motor_time_constant=1.3)
    assert s.mass == pytest.approx(1.2 * PARAMS.mass, rel=1e-12)
    assert s.k_thrust == pytest.approx(0.9 * PARAMS.k_thrust, rel=1e-12)
    assert s.k_torque == pytest.approx(1.05 * PARAMS.k_torque, rel=1e-12)
    assert s.motor_time_constant == pytest.approx(1.3 * PARAMS.motor_time_constant, rel=1e-12)
    expected_I = np.diag(np.diag(PARAMS.inertia) * np.array([0.8, 1.1, 1.3]))
    assert s.inertia.shape == (3, 3)
    assert s.inertia == pytest.approx(expected_I, rel=1e-12, abs=0.0)    # off-diagonals stay 0
    unchanged_fields_equal(s, PARAMS)


def test_scaled_params_does_not_change_the_nominal():
    I_before = PARAMS.inertia.copy()
    m_before = PARAMS.mass
    scaled_params(PARAMS, mass=2.0, inertia=(2.0, 2.0, 2.0))
    assert PARAMS.mass == m_before
    assert np.array_equal(PARAMS.inertia, I_before)


# --- random_mismatch ---------------------------------------------------------------------

def test_random_mismatch_returns_params_and_factors():
    p, factors = random_mismatch(PARAMS, np.random.default_rng(1))
    assert isinstance(p, VehicleParams)
    assert set(factors) == VARIED
    assert len(factors["inertia"]) == 3


def test_random_mismatch_factors_match_the_params():
    p, f = random_mismatch(PARAMS, np.random.default_rng(2))
    assert p.mass == pytest.approx(f["mass"] * PARAMS.mass, rel=1e-12)
    assert p.k_thrust == pytest.approx(f["k_thrust"] * PARAMS.k_thrust, rel=1e-12)
    assert p.k_torque == pytest.approx(f["k_torque"] * PARAMS.k_torque, rel=1e-12)
    assert p.motor_time_constant == pytest.approx(
        f["motor_time_constant"] * PARAMS.motor_time_constant, rel=1e-12)
    assert np.diag(p.inertia) == pytest.approx(
        np.diag(PARAMS.inertia) * np.asarray(f["inertia"]), rel=1e-12)
    unchanged_fields_equal(p, PARAMS)


def test_random_mismatch_gives_plain_numbers_the_plant_can_use():
    # scalar parameters must stay plain numbers (shape (), not shape (1,)), or the equations of
    # motion cannot build their force vectors
    from quadsim.plant import hover_trim, plant_derivative
    p, f = random_mismatch(PARAMS, np.random.default_rng(4))
    for name in ["mass", "k_thrust", "k_torque", "motor_time_constant"]:
        assert np.ndim(getattr(p, name)) == 0, name
        assert np.ndim(f[name]) == 0, name
    x, w = hover_trim(p)
    assert plant_derivative(0.0, x, w, p) == pytest.approx(np.zeros(16), abs=1e-9)


def test_random_mismatch_is_seeded():
    _, a = random_mismatch(PARAMS, np.random.default_rng(7))
    _, b = random_mismatch(PARAMS, np.random.default_rng(7))
    _, c = random_mismatch(PARAMS, np.random.default_rng(8))
    assert all(np.array_equal(a[k], b[k]) for k in a)
    assert not all(np.array_equal(a[k], c[k]) for k in a)


def test_random_mismatch_does_not_use_the_global_generator():
    np.random.seed(0)
    before = np.random.random()
    np.random.seed(0)
    random_mismatch(PARAMS, np.random.default_rng(3))
    assert np.random.random() == before


def test_random_mismatch_zero_spread_is_nominal():
    zero = MismatchSpread(0.0, 0.0, 0.0, 0.0, 0.0)
    p, f = random_mismatch(PARAMS, np.random.default_rng(1), zero)
    assert p.mass == PARAMS.mass and np.array_equal(p.inertia, PARAMS.inertia)
    assert f["mass"] == 1.0


# 4000 draws: each factor must stay inside [1 - s, 1 + s] and look uniform there.
# A uniform draw on [1 - s, 1 + s] has mean 1 and standard deviation s / sqrt(3).

@pytest.fixture(scope="module")
def many_factors():
    rng = np.random.default_rng(31)
    draws = [random_mismatch(PARAMS, rng)[1] for _ in range(4000)]
    return {k: np.array([d[k] for d in draws]) for k in VARIED}


@pytest.mark.parametrize("name, s", [("mass", 0.20), ("inertia", 0.20), ("k_thrust", 0.10),
                                     ("k_torque", 0.10), ("motor_time_constant", 0.30)])
def test_random_mismatch_uniform_in_range(many_factors, name, s):
    f = many_factors[name]
    assert f.min() >= 1 - s and f.max() <= 1 + s
    assert f.min() < 1 - 0.95 * s and f.max() > 1 + 0.95 * s      # uses the whole range
    assert np.mean(f) == pytest.approx(1.0, abs=0.05 * s)
    assert np.std(f) == pytest.approx(s / np.sqrt(3), rel=0.05)


def test_random_mismatch_factors_independent(many_factors):
    cols = np.column_stack([many_factors["mass"], many_factors["inertia"],
                            many_factors["k_thrust"], many_factors["k_torque"],
                            many_factors["motor_time_constant"]])
    c = np.corrcoef(cols.T)
    assert np.max(np.abs(c[~np.eye(7, dtype=bool)])) < 0.06


# --- the runner: a mismatched plant, a nominal controller --------------------------------
# These build the plant copy with dataclasses.replace, not scaled_params, so they test the
# runner on its own.

def test_runner_plant_params_default_is_the_nominal(tmp_path):
    _, a, _, _ = run("T4", controller="pid", animation=False, output_dir=tmp_path)
    _, b, _, _ = run("T4", controller="pid", animation=False, output_dir=tmp_path,
                     plant_params=PARAMS)
    np.testing.assert_array_equal(a, b)


def test_runner_controller_keeps_the_nominal_model(tmp_path):
    # open loop: the controller commands the NOMINAL hover trim. A plant 20 % heavier starts
    # at its own trim (at rest), then the rotors slow to the nominal command and it sinks.
    from dataclasses import replace
    heavy = replace(PARAMS, mass=1.2 * PARAMS.mass)
    _, states, commands, _ = run("check_hover", animation=False, output_dir=tmp_path,
                                 plant_params=heavy)
    _, nominal, nominal_cmd, _ = run("check_hover", animation=False, output_dir=tmp_path)
    np.testing.assert_array_equal(commands, nominal_cmd)          # controller unchanged
    assert states[0, 12] > nominal[0, 12]                          # plant starts at its trim
    assert states[-1, 2] < states[0, 2] - 0.5                      # and sinks


# --- the runner's --mismatch option ------------------------------------------------------

def test_runner_fixed_mismatch_heavier_plant_sinks_open_loop(tmp_path):
    _, states, _, _ = run("check_hover", animation=False, output_dir=tmp_path,
                          mismatch="mass=1.2")
    assert states[-1, 2] < states[0, 2] - 0.5


def test_runner_fixed_mismatch_matches_plant_params(tmp_path):
    _, a, _, _ = run("T4", controller="pid", animation=False, output_dir=tmp_path,
                     mismatch="mass=1.2,inertia=0.9,k_thrust=1.05")
    _, b, _, _ = run("T4", controller="pid", animation=False, output_dir=tmp_path,
                     plant_params=scaled_params(PARAMS, mass=1.2, inertia=(0.9, 0.9, 0.9),
                                                k_thrust=1.05))
    np.testing.assert_array_equal(a, b)


def test_runner_random_mismatch_is_seeded_and_needs_a_seed(tmp_path):
    kw = dict(controller="pid", animation=False, output_dir=tmp_path, mismatch="random")
    with pytest.raises(ValueError):
        run("T4", **kw)
    _, a, _, _ = run("T4", seed=3, **kw)
    _, b, _, _ = run("T4", seed=3, **kw)
    _, c, _, _ = run("T4", seed=4, **kw)
    np.testing.assert_array_equal(a, b)
    assert not np.array_equal(a, c)


def test_runner_mismatch_does_not_change_the_wind(tmp_path):
    kw = dict(controller="pid", animation=False, output_dir=tmp_path, wind="random", seed=3)
    run("T4", **kw)
    plain = np.load(tmp_path / "T4" / "run.npz")["wind"]
    run("T4", mismatch="random", **kw)
    mismatched = np.load(tmp_path / "T4" / "run.npz")["wind"]
    np.testing.assert_array_equal(plain, mismatched)


def test_runner_mismatch_refused_on_evaluation_and_bad_specs(tmp_path):
    with pytest.raises(PermissionError):
        run("E1", controller="pid", evaluation=True, animation=False, output_dir=tmp_path,
            mismatch="mass=1.2")
    for bad in ["mass", "weight=1.2", "mass=1.2,,"]:
        with pytest.raises(ValueError):
            run("T4", controller="pid", animation=False, output_dir=tmp_path, mismatch=bad)
