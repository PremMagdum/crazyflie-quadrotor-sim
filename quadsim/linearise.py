"""Linearisation about an equilibrium (step 6a).

Near an operating point (x0, u0), a nonlinear model  x_dot = f(x, u)  behaves like

    d(dx)/dt  ~=  A @ dx + B @ du,      dx = x - x0,  du = u - u0,

    A = df/dx at (x0, u0), shape (n, n)      B = df/du at (x0, u0), shape (n, m)

Two ways to get A and B are written here, so each checks the other:
    numerical_jacobian:    central differences on any f(x, u)
    hover_model_analytic:  the small-angle hover model derived by hand
"""

import numpy as np


def numerical_jacobian(f, x0: np.ndarray, u0: np.ndarray, eps: float = 1e-6):
    """A = df/dx and B = df/du at (x0, u0), by central differences.

    Column j of A is how x_dot changes when state j alone is nudged:
        A[:, j] ~= (f(x0 + eps*e_j, u0) - f(x0 - eps*e_j, u0)) / (2*eps)
    and the same for B, nudging one input at a time.

    Args:
        f:   function f(x, u) -> x_dot, with x shape (n,), u shape (m,), x_dot shape (n,).
             Fix any other arguments first, e.g.
                 f = lambda x, u: state_derivative(0.0, x, u, params)
        x0:  operating-point state, shape (n,)
        u0:  operating-point input, shape (m,)
        eps: the nudge size, in the units of each variable

    Returns:
        (A, B): A shape (n, n), B shape (n, m).
        x0 and u0 are left unchanged.
    """

    n = x0.shape[0]
    m = u0.shape[0]

    A = np.zeros((n, n))
    B = np.zeros((n, m))

    for j in range(n):
        e_j = np.zeros(n)
        e_j[j] = 1
        A[:, j] = ((f(x0 + eps * e_j, u0) - f(x0 - eps * e_j, u0))
                   / (2 * eps))

    for k in range(m):
        e_k = np.zeros(m)
        e_k[k] = 1
        B[:, k] = ((f(x0, u0 + eps * e_k) - f(x0, u0 - eps * e_k))
                   / (2 * eps))
        
    return A, B


def hover_model_analytic(params):
    """A and B of the 12-state rigid body about hover, derived by hand (small angles).

    State dx (12,): deviations of [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r] from hover.
    Input du (4,):  deviations of [T, tau_x, tau_y, tau_z] from [m*g, 0, 0, 0].
    Hover: level (psi = 0), at rest, still air.

    Args:
        params: VehicleParams (mass, gravity, inertia, linear_drag)

    Returns:
        (A, B): A shape (12, 12), B shape (12, 4).
    """

    A = np.zeros((12, 12))
    B = np.zeros((12, 4))

    I_inv = np.linalg.inv(params.inertia)
    g = params.gravity
    c_over_m = params.linear_drag / params.mass
    
    A[0:3, 3:6] = np.eye(3)                     # position
    A[3:6, 3:6] = -np.diag(c_over_m)          # velocity
    A[3, 7] = g                                 # tilt theta
    A[4, 6] = -g                                # tilt phi ( and tilt psi is 0 for A)
    A[6:9, 9:] = np.eye(3)                      # angles
    # A is zero for all the rates

    B[5, 0] = 1/params.mass                    # thrust
    B[9:, 1:] = I_inv

    return A, B


def controllability_matrix(A: np.ndarray, B: np.ndarray) -> np.ndarray:
    """The controllability matrix  C = [B, AB, A²B, ..., A^(n-1) B]  (step 6b).

    The system dx_dot = A dx + B du is controllable (some input can drive any start state to
    any end state in finite time) exactly when C has full rank n.

    Args:
        A: shape (n, n)
        B: shape (n, m)

    Returns:
        C, shape (n, n*m): the n blocks A^k @ B side by side, k = 0 first.
        A and B are left unchanged.
    """

    n = B.shape[0]
    C = B.copy()
    last = B.copy()

    for i in range(1, n):
        last = A @ last
        C = np.hstack((C, last))

    return C


def pbh_controllable(A: np.ndarray, B: np.ndarray) -> bool:
    """Controllability by the PBH (Popov-Belevitch-Hautus) test.

    (A, B) is controllable exactly when, at every eigenvalue lam of A,

        rank [lam*I - A,  B] = n.

    It says the same thing as the rank of [B, AB, ..., A^(n-1) B], but needs no powers of A, so
    it stays reliable when A has poles of very different speeds (the 16-state model: there the
    powers reach ~1e18 and the Kalman matrix loses rank to rounding).

    Args:
        A: shape (n, n)
        B: shape (n, m)

    Returns:
        True if every eigenvalue passes, else False.
    """
    n = A.shape[0]
    for lam in np.linalg.eigvals(A):
        M = np.hstack((lam * np.eye(n) - A, B))     # complex if lam is complex: rank still works
        if np.linalg.matrix_rank(M) < n:
            return False
    return True


def augment_with_integrators(A: np.ndarray, B: np.ndarray, rows):
    """Add integral-of-error states for LQI (step 6, integral action).

    For each state index i in rows, a new state  zeta_k = integral of dx_i dt  is added after the
    existing n states, so  zeta_k_dot = dx_i  (in deviation terms the setpoint is 0, so the
    integral of the state deviation IS the integral of the error). The inputs do not act on
    the new states directly.

        A_aug = [[A, 0],          B_aug = [[B],
                 [S, 0]]                   [0]]

    where S (k, n) picks out the rows: S[k, rows[k]] = 1, zeros elsewhere.

    Args:
        A:    shape (n, n)
        B:    shape (n, m)
        rows: sequence of k state indices, e.g. [0, 1, 2] for x, y, z

    Returns:
        (A_aug, B_aug): A_aug shape (n + k, n + k), B_aug shape (n + k, m).
        A and B are left unchanged.
    """

    n, m = np.shape(B)

    A_aug = np.zeros((n + len(rows), n + len(rows)))
    B_aug = np.zeros((n + len(rows), m))
    S = np.zeros((len(rows), n))

    for k in range(len(rows)):
        S[k, rows[k]] = 1

    A_aug[:n, :n] = A
    A_aug[n:, :n] = S
    B_aug[:n, :] = B
    return A_aug, B_aug
