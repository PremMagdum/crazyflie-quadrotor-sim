"""Step 10 tests: the recalculated LQR margins (tools/delay_diagnosis.py)."""

import numpy as np
import pytest

from quadsim.margins import lqr_loop, virtual_input_matrix
from quadsim.params import load_vehicle
from tools.delay_diagnosis import (lower_gain_margin, lqr_loop_response, smallest_delay_margin,
                                   true_rotor_kick)

FREQS = np.array([0.3, 3.0, 30.0, 300.0])


@pytest.mark.parametrize("channel", range(4))
def test_measured_rotor_speeds_give_back_the_step_7_loop(channel):
    # a different method (determinants) must reproduce the state-space lqr_loop
    d = np.load("matlab/lqr_design.npz")
    J = virtual_input_matrix(load_vehicle(), d["omega_trim"])
    L = lqr_loop(d["A_design"], d["B_design"], d["K"], J, channel)
    expected = [complex(np.squeeze(L(1j * w))) for w in FREQS]
    np.testing.assert_allclose(lqr_loop_response(channel, False, False, FREQS), expected,
                               rtol=1e-5)


def test_estimating_the_rotor_speeds_changes_the_loop():
    a = lqr_loop_response(1, False, False, FREQS)
    b = lqr_loop_response(1, True, False, FREQS)
    assert np.all(np.abs(a - b) > 0.1 * np.abs(b))


def test_margin_reader_on_a_known_loop():
    # L = 10 / s: crossover 10 rad/s, phase margin 90 deg, delay margin (pi/2)/10 s = 157 ms
    w = np.logspace(-1, 3, 20000)
    dm, pm, w_gc = smallest_delay_margin(10 / (1j * w), w)
    assert pm == pytest.approx(90.0)
    assert w_gc == pytest.approx(10.0, rel=1e-3)
    assert dm == pytest.approx(157.08, rel=1e-3)
    assert lower_gain_margin(10 / (1j * w)) == 0.0


def test_both_versions_are_stable_without_delay():
    assert true_rotor_kick((True, 0)) and true_rotor_kick((False, 0))
