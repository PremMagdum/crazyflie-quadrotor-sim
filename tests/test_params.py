"""Checks that config/vehicle.yaml loads into the values the simulator uses."""

import numpy as np

from quadsim.params import load_vehicle


def test_vehicle_loads_with_expected_values():
    p = load_vehicle()
    assert p.mass == 0.028
    assert p.inertia.shape == (3, 3)
    np.testing.assert_allclose(np.diag(p.inertia), [16.571710e-6, 16.655602e-6, 29.261652e-6])
    assert np.count_nonzero(p.inertia - np.diag(np.diag(p.inertia))) == 0   # diagonal only
    assert p.omega_min == 0.0 and p.omega_max > 3000
