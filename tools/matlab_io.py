"""Step 8: move the LQR problem to MATLAB and MATLAB's gain back.

    python -m tools.matlab_io export        # matlab/lqr_design.npz -> matlab/lqr_problem.mat
    python -m tools.matlab_io compare       # matlab/lqr_gain.mat: K_MATLAB vs K_Python
    python -m tools.matlab_io crosscheck --evaluation
                                            # E1-E4 once with each gain; how far apart the runs are

Round trip:
  1. `export` writes the design problem in MATLAB's .mat format (scipy.io.savemat).
  2. matlab/design_lqr.m loads it, computes K = lqr(A, B, Q, R) and saves
     matlab/lqr_gain.mat (with `save('lqr_gain.mat', 'K', ...)`; the default .mat format,
     NOT -v7.3, which scipy cannot read).
  3. `compare` reads K back and reports max |K_MATLAB - K_Python|, the relative difference
     and the closed-loop poles of both.
  4. `crosscheck` runs the evaluation scenarios E1-E4 with each K and reports the largest
     difference in the states, the rotor commands and the scored metrics.

What lqr_problem.mat holds (all float64; MATLAB sees the same names):
    A (19, 19), B (19, 4)  the LQI design model (16 plant states + x, y, z error integrals),
                           x' = A x + B du, du = rotor speed commands minus hover [rad/s]
    Q (19, 19), R (4, 4)   the weights the Python design used
    J (4, 4)               d[T, tau_x, tau_y, tau_z]/d[w1..w4] at hover (for the margins)
    K_python (4, 19)       Python's gain, du = -K x
    poles_python (19, 1)   eig(A - B K_python), complex
    A_plant (16, 16), B_plant (16, 4), x_trim (16, 1), omega_trim (4, 1)
    state_names            cell array of 19 names, in state order
    source                 text: which file and design this came from
"""

import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.io import loadmat, savemat

ROOT = Path(__file__).resolve().parent.parent
DESIGN_FILE = ROOT / "matlab" / "lqr_design.npz"
PROBLEM_FILE = ROOT / "matlab" / "lqr_problem.mat"
GAIN_FILE = ROOT / "matlab" / "lqr_gain.mat"
SCENARIOS = ("E1", "E2", "E3a", "E3b", "E4")

STATE_NAMES = ["x", "y", "z", "vx", "vy", "vz", "phi", "theta", "psi", "p", "q", "r",
               "w1", "w2", "w3", "w4", "int_x", "int_y", "int_z"]


def closed_loop_poles(A, B, K) -> np.ndarray:
    """eig(A - B K), sorted slowest first (largest real part), then by imaginary part."""
    poles = np.linalg.eigvals(A - B @ K)
    return poles[np.lexsort((poles.imag, -poles.real))]


def problem_dict(design) -> dict:
    """The arrays for lqr_problem.mat from a loaded lqr_design.npz (or any dict like it)."""
    from quadsim.margins import virtual_input_matrix
    from quadsim.params import load_vehicle

    A, B, K = design["A_design"], design["B_design"], design["K"]
    if A.shape[0] != len(STATE_NAMES):
        raise ValueError(f"expected the 19-state LQI design, got {A.shape[0]} states")
    J = virtual_input_matrix(load_vehicle(), design["omega_trim"])
    return {
        "A": A, "B": B, "Q": design["Q"], "R": design["R"], "J": J,
        "K_python": K,
        "poles_python": closed_loop_poles(A, B, K).reshape(-1, 1),
        "A_plant": design["A"], "B_plant": design["B"],
        "x_trim": design["x_trim"].reshape(-1, 1),
        "omega_trim": design["omega_trim"].reshape(-1, 1),
        "state_names": np.array(STATE_NAMES, dtype=object),
        "source": "quadsim tools.matlab_io export from matlab/lqr_design.npz (step 6 LQI design)",
    }


def export(design_file=DESIGN_FILE, out=PROBLEM_FILE) -> Path:
    """Write lqr_problem.mat. Returns its path."""
    design = dict(np.load(design_file))
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    savemat(out, problem_dict(design), do_compression=False, oned_as="column")
    return out


def load_matlab_gain(path=GAIN_FILE) -> np.ndarray:
    """K from a .mat file MATLAB saved, shape (4, 19)."""
    try:
        data = loadmat(path)
    except NotImplementedError as err:           # scipy raises this for -v7.3 (HDF5) files
        raise ValueError(f"{path} is a -v7.3 .mat file; save it without -v7.3") from err
    if "K" not in data:
        raise KeyError(f"{path} has no variable K (it has {sorted(k for k in data if not k.startswith('__'))})")
    K = np.asarray(data["K"], dtype=float)
    if K.shape != (4, len(STATE_NAMES)):
        raise ValueError(f"K in {path} has shape {K.shape}, expected (4, {len(STATE_NAMES)})")
    return K


def compare_gains(K_matlab, K_python, A, B) -> dict:
    """How far apart two gains are, entry by entry and in the closed-loop poles."""
    diff = np.abs(K_matlab - K_python)
    i, j = np.unravel_index(np.argmax(diff), diff.shape)
    p_m, p_p = closed_loop_poles(A, B, K_matlab), closed_loop_poles(A, B, K_python)
    return {
        "max_abs": float(diff.max()),
        "max_abs_at": (int(i), int(j)),
        "max_rel": float(diff.max() / np.abs(K_python).max()),   # relative to the largest gain
        "max_entry_rel": float(np.max(diff / np.maximum(np.abs(K_python), 1e-300))),
        "max_abs_K": float(np.abs(K_python).max()),
        "pole_gap": float(np.max(np.abs(p_m - p_p))),
        "poles_matlab": p_m, "poles_python": p_p,
    }


def print_comparison(c, tolerance=None) -> bool:
    i, j = c["max_abs_at"]
    print(f"max |K_MATLAB - K_Python|       = {c['max_abs']:.3e}   "
          f"(at K[{i}, {j}], input w{i + 1}, state {STATE_NAMES[j]})")
    print(f"largest |K_Python| entry        = {c['max_abs_K']:.3e}")
    print(f"max |difference| / max |K|      = {c['max_rel']:.3e}")
    print(f"largest entry-wise relative gap = {c['max_entry_rel']:.3e}  "
          "(blows up for entries near zero; read with care)")
    print(f"max closed-loop pole difference = {c['pole_gap']:.3e} rad/s")
    if tolerance is None:
        print("No tolerance given (--tolerance): nothing passed or failed.")
        return True
    ok = c["max_rel"] <= tolerance
    print(f"Tolerance (max |difference| / max |K|) {tolerance:.1e}: {'PASS' if ok else 'FAIL'}")
    return ok


def same_3sf(a: float, b: float) -> bool:
    """True if a and b print the same to 3 significant figures (results.md E0 item 2)."""
    return f"{a:.3g}" == f"{b:.3g}"


def crosscheck(K_matlab, scenarios=SCENARIOS) -> dict:
    """Run each scenario with the Python K and with K_matlab; the largest differences."""
    from quadsim.params import load_vehicle
    from quadsim.scenarios import load_scenario
    from tools.evaluate import score
    from tools.run_scenario import run

    params = load_vehicle()
    out = {}
    for name in scenarios:
        scenario = load_scenario(name)
        runs = {}
        for label, K in (("python", None), ("matlab", K_matlab)):
            t, x, u, refs = run(name, controller="lqr", evaluation=True, save=False,
                                lqr_gain=K)
            runs[label] = (t, x, u, score(scenario, t, x, u, refs, params))
        (_, x_p, u_p, s_p), (_, x_m, u_m, s_m) = runs["python"], runs["matlab"]
        out[name] = {
            "position": float(np.abs(x_m[:, :3] - x_p[:, :3]).max()),
            "attitude": float(np.abs(x_m[:, 6:9] - x_p[:, 6:9]).max()),
            "command": float(np.abs(u_m - u_p).max()),
            "metric": max(abs(a["value"] - b["value"]) for a, b in zip(s_m, s_p)),
            "same_verdicts": all(a["pass"] == b["pass"] for a, b in zip(s_m, s_p)),
            "same_3sf": all(same_3sf(a["value"], b["value"]) for a, b in zip(s_m, s_p)),
            "bit_identical": bool(np.array_equal(x_m, x_p) and np.array_equal(u_m, u_p)),
        }
    return out


def print_crosscheck(results) -> bool:
    print(f"{'scenario':<9}{'max |dpos| [m]':>16}{'max |dangle| [rad]':>20}"
          f"{'max |dcmd| [rad/s]':>20}{'max |dmetric|':>15}{'same pass/fail':>16}"
          f"{'same to 3 s.f.':>16}{'bit-identical':>15}")
    for name, r in results.items():
        print(f"{name:<9}{r['position']:>16.2e}{r['attitude']:>20.2e}{r['command']:>20.2e}"
              f"{r['metric']:>15.2e}{('yes' if r['same_verdicts'] else 'NO'):>16}"
              f"{('yes' if r['same_3sf'] else 'NO'):>16}"
              f"{('yes' if r['bit_identical'] else 'no'):>15}")
    ok = all(r["same_verdicts"] and r["same_3sf"] for r in results.values())
    print(f"results.md E0 item 2 (same pass/fail, metrics to 3 s.f.): {'PASS' if ok else 'FAIL'}")
    return ok


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("export", help="write matlab/lqr_problem.mat")
    p_cmp = sub.add_parser("compare", help="compare matlab/lqr_gain.mat with the Python K")
    p_cmp.add_argument("--gain", default=str(GAIN_FILE))
    p_cmp.add_argument("--tolerance", type=float, default=None,
                       help="pass if max |difference| / max |K| is at most this")
    p_x = sub.add_parser("crosscheck", help="E1-E4 with each gain (evaluation suite)")
    p_x.add_argument("--gain", default=str(GAIN_FILE))
    p_x.add_argument("--evaluation", action="store_true",
                     help="confirm: these are evaluation scenarios (results are post-decision)")
    args = parser.parse_args(argv)

    if args.command == "export":
        print(f"Saved {export()}")
        return 0

    design = np.load(DESIGN_FILE)
    K_matlab = load_matlab_gain(args.gain)
    if args.command == "compare":
        c = compare_gains(K_matlab, design["K"], design["A_design"], design["B_design"])
        return 0 if print_comparison(c, args.tolerance) else 1

    if not args.evaluation:
        print("crosscheck runs the evaluation suite E1-E4 (results.md A2). Pass --evaluation "
              "to confirm; label the numbers post-decision in results.md.")
        return 2
    return 0 if print_crosscheck(crosscheck(K_matlab)) else 1


if __name__ == "__main__":
    sys.exit(main())
