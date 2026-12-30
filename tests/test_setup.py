"""Step 0 smoke test: checks the environment and package are set up.

Real physics tests arrive in step 1 (free fall, single-axis torque, ...).
"""


def test_quadsim_imports():
    import quadsim  # noqa: F401  (fails if the package or pythonpath is broken)


def test_libraries_available():
    import numpy, scipy, matplotlib, yaml, control  # noqa: F401, E401
