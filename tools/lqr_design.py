"""Compute the LQR gain on the 16-state hover model and save A, B, Q, R and K (step 6).

    python -m tools.lqr_design                # uses config/lqr_weights.yaml
    python -m tools.lqr_design --out other.npz

Steps:
  1. hover trim of the 16-state plant (12 rigid-body states + 4 rotor speeds)
  2. A, B by central differences on plant_derivative (numerical_jacobian);
     the rigid-body block is checked against the analytic hover model
  3. controllability: Kalman rank (controllability_matrix) and the PBH test
  4. Q, R from the weights file; with integral_limits (LQI), A and B are augmented with the
     x, y, z error integrals (augment_with_integrators) to 19 states; K from lqr_gain
  5. print the closed-loop poles, save everything to an .npz file

The .npz file holds: A (16, 16), B (16, 4) (the plant model), A_design, B_design (19 states with
LQI, else equal to A, B), Q, R (4, 4), K (4, 16 or 19), P,
x_trim (16,), omega_trim (4,), and the weights file text, so a saved design says what made it.
"""

import argparse
from pathlib import Path

import numpy as np

from quadsim.controllers.lqr import lqr_gain
from quadsim.linearise import (augment_with_integrators, controllability_matrix,
                               hover_model_analytic, numerical_jacobian, pbh_controllable)
from quadsim.lqr_weights import DEFAULT_WEIGHTS_FILE, load_lqr_weights, weight_matrices
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim, plant_derivative

DEFAULT_OUT = Path(__file__).resolve().parent.parent / "outputs" / "lqr" / "lqr_design.npz"


def design(params, weights):
    """Linearise, check and solve. Returns a dict of the design's arrays."""
    x_trim, omega_trim = hover_trim(params)
    f = lambda x, u: plant_derivative(0.0, x, u, params)
    A, B = numerical_jacobian(f, x_trim, omega_trim)

    Q, R = weight_matrices(weights)
    if weights.get("integral_limits") is None:
        A_design, B_design = A, B
    else:
        A_design, B_design = augment_with_integrators(A, B, [0, 1, 2])
    K, P = lqr_gain(A_design, B_design, Q, R)
    return {"A": A, "B": B, "A_design": A_design, "B_design": B_design,
            "Q": Q, "R": R, "K": K, "P": P,
            "x_trim": x_trim, "omega_trim": omega_trim}


def describe(d, params):
    """Print the checks and the closed-loop poles."""
    A, B, K = d["A_design"], d["B_design"], d["K"]
    print(f"Design model: {A.shape[0]} states"
          + (" (16 + 3 error integrals, LQI)" if A.shape[0] == 19 else " (plain LQR)"))

    A12, _ = hover_model_analytic(params)
    body_gap = np.abs(d["A"][:12, :12] - A12).max()
    print(f"Rigid-body block of A vs analytic hover model: max difference {body_gap:.2e}")

    C = controllability_matrix(A, B)
    sv = np.linalg.svd(C, compute_uv=False)
    rank = np.linalg.matrix_rank(C)
    print(f"Controllability matrix rank: {rank} of {A.shape[0]} "
          f"(singular values span {sv.max() / sv.min():.1e})")
    if sv.max() / sv.min() > 1e12:
        print("  -> too badly conditioned for double precision (about 16 digits): this rank is not"
              " reliable. High powers of A (motor poles near -15.5) swamp the slow columns.")
    print(f"PBH test (no powers of A): {'controllable' if pbh_controllable(A, B) else 'NOT controllable'}")

    poles = np.linalg.eigvals(A - B @ K)
    poles = poles[np.argsort(poles.real)[::-1]]       # slowest first
    print("\nClosed-loop poles (slowest first):")
    print(f"  {'real':>9} {'imag':>9} {'damping':>8} {'freq [Hz]':>10}")
    for s in poles:
        zeta = -s.real / abs(s)
        print(f"  {s.real:9.3f} {s.imag:+9.3f} {zeta:8.3f} {abs(s.imag) / (2 * np.pi):10.3f}")
    print(f"\nSlowest pole real part {poles.real.max():.3f}; worst damping "
          f"{np.min(-poles.real / np.abs(poles)):.3f}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--weights", default=str(DEFAULT_WEIGHTS_FILE))
    parser.add_argument("--out", default=str(DEFAULT_OUT))
    args = parser.parse_args(argv)

    params = load_vehicle()
    weights = load_lqr_weights(args.weights)
    d = design(params, weights)
    describe(d, params)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    weights_text = Path(args.weights).read_text(encoding="utf-8")
    np.savez(out, **d, weights_file=weights_text)
    print(f"\nSaved {out}")


if __name__ == "__main__":
    main()
