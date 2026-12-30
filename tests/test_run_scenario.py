"""Step 3b tests: the one-command scenario runner, its plots and the animation.

Step 3 gate: any scenario can be run from one command and gives plots plus an
animation. These runs use the open-loop controller; known answers come from step 2.
"""

import numpy as np
import pytest
from PIL import Image

from quadsim.params import load_vehicle, without_drag
from tools.animate import animate
from tools.run_scenario import main, run


def test_check_tilt_through_the_runner_matches_step_2(tmp_path):
    times, states, commands, refs = run("check_tilt", animation=False, output_dir=tmp_path,
                                        params=without_drag(load_vehicle()))   # drag-free formula
    expected_y = -0.5 * load_vehicle().gravity * np.sin(np.deg2rad(1.0)) * 5.0**2
    assert states[-1, 1] == pytest.approx(expected_y, rel=1e-6)
    for name in ["states.png", "tracking.png", "rotors.png", "run.npz"]:
        assert (tmp_path / "check_tilt" / name).exists()
    saved = np.load(tmp_path / "check_tilt" / "run.npz")
    np.testing.assert_array_equal(saved["states"], states)
    assert saved["refs"].shape == (len(times), 6)
    assert commands.shape == (len(times) - 1, 4)


def test_check_hover_stays_put(tmp_path):
    _, states, _, _ = run("check_hover", animation=False, output_dir=tmp_path)
    np.testing.assert_allclose(states[:, 0:12], np.tile(states[0, 0:12], (len(states), 1)),
                               atol=1e-9)


def test_tuning_scenario_runs_with_attitude_reference(tmp_path):
    _, _, _, refs = run("T1", animation=False, output_dir=tmp_path)
    assert refs[0, 3] == pytest.approx(np.deg2rad(10.0))    # roll reference column


def test_evaluation_suite_needs_the_flag(tmp_path):
    with pytest.raises(PermissionError):
        run("E1", animation=False, output_dir=tmp_path)
    assert not (tmp_path / "E1").exists()


def test_cli_one_command_gives_plots_and_animation(tmp_path):
    # The step 3 gate, exactly as a user would type it (a short GIF to keep the test quick).
    assert main(["check_mismatch", "--out", str(tmp_path), "--speed", "10"]) == 0
    out = tmp_path / "check_mismatch"
    for name in ["states.png", "tracking.png", "rotors.png", "animation.gif", "run.npz"]:
        assert (out / name).exists(), name
    assert Image.open(out / "animation.gif").n_frames > 1


def test_cli_list_and_bad_name(capsys):
    assert main(["--list"]) == 0
    assert "E4" in capsys.readouterr().out
    assert main(["no_such_scenario", "--no-animation"]) == 1


def test_animation_frame_count_and_speed(tmp_path):
    # 2 s at 1 kHz, 25 fps real time: one frame every 40 physics steps -> 51 frames.
    times = np.arange(2001) * 1e-3
    states = np.zeros((2001, 16))
    states[:, 2] = 1.0 + 0.1 * times            # climbing slowly
    assert animate(times, states, tmp_path / "a.gif") == 51
    assert animate(times, states, tmp_path / "b.gif", speed=2.0) == 26
    assert Image.open(tmp_path / "a.gif").n_frames == 51


def test_runner_uses_the_params_it_is_given(tmp_path):
    # with drag the 1 deg drift is a little smaller than the drag-free formula
    _, with_drag, _, _ = run("check_tilt", animation=False, output_dir=tmp_path)
    _, no_drag, _, _ = run("check_tilt", animation=False, output_dir=tmp_path,
                           params=without_drag(load_vehicle()))
    assert abs(with_drag[-1, 1]) < abs(no_drag[-1, 1])


# --- step 5: wind and sensor noise through the runner ------------------------------------

def test_tuning_run_with_noise_needs_a_seed(tmp_path):
    with pytest.raises(ValueError):
        run("T4", controller="pid", animation=False, output_dir=tmp_path, effects="all")


def test_tuning_seeds_are_1_to_99(tmp_path):
    with pytest.raises(ValueError):
        run("T4", controller="pid", animation=False, output_dir=tmp_path, effects="all",
            seed=501)


def test_evaluation_effects_cannot_be_overridden(tmp_path):
    with pytest.raises(PermissionError):
        run("E1", controller="pid", evaluation=True, animation=False, output_dir=tmp_path,
            effects="none")


def test_default_tuning_run_is_still_perfect_sensing(tmp_path):
    _, a, _, _ = run("T4", controller="pid", animation=False, output_dir=tmp_path)
    _, b, _, _ = run("T4", controller="pid", animation=False, output_dir=tmp_path,
                     effects="none", wind="none")
    np.testing.assert_array_equal(a, b)
    assert not np.any(np.load(tmp_path / "T4" / "run.npz")["wind"])


def test_noise_is_seeded(tmp_path):
    kw = dict(controller="pid", animation=False, output_dir=tmp_path, effects="all")
    _, a, _, _ = run("T4", seed=3, **kw)
    _, b, _, _ = run("T4", seed=3, **kw)
    _, c, _, _ = run("T4", seed=4, **kw)
    _, clean, _, _ = run("T4", controller="pid", animation=False, output_dir=tmp_path)
    np.testing.assert_array_equal(a, b)
    assert not np.array_equal(a, c)
    assert not np.array_equal(a, clean)


def test_wind_and_noise_use_separate_streams(tmp_path):
    # the same seed gives the same gusts whether the noise is on or off
    kw = dict(controller="pid", animation=False, output_dir=tmp_path, wind="random", seed=3)
    run("T4", effects="none", **kw)
    quiet = np.load(tmp_path / "T4" / "run.npz")["wind"]
    run("T4", effects="all", **kw)
    noisy = np.load(tmp_path / "T4" / "run.npz")["wind"]
    np.testing.assert_array_equal(quiet, noisy)
    assert np.std(quiet[:, 0]) > 0.0


def test_step_gust_pushes_open_loop_hover_downwind_after_2_s(tmp_path):
    times, states, _, _ = run("check_hover", animation=False, output_dir=tmp_path, wind="step")
    before = times <= 2.0
    np.testing.assert_allclose(states[before, 0:12],
                               np.tile(states[0, 0:12], (before.sum(), 1)), atol=1e-9)
    assert states[-1, 3] > 0.0 and states[-1, 0] > 0.0          # drifting along +x
    wind = np.load(tmp_path / "check_hover" / "run.npz")["wind"]
    assert wind[0, 0] == 0.0 and wind[-1, 0] == 2.0


def test_cli_effects_flags(tmp_path):
    assert main(["T4", "--controller", "pid", "--effects", "all", "--wind", "step",
                 "--seed", "3", "--no-animation", "--out", str(tmp_path)]) == 0
    assert main(["T4", "--controller", "pid", "--effects", "all", "--no-animation",
                 "--out", str(tmp_path)]) == 1                   # no seed
