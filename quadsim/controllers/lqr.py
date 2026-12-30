"""LQR design on the linearised hover model (step 6c).

The LQR picks the gain K in  du = -K dx  that minimises

    J = integral of ( dxᵀ Q dx + duᵀ R du ) dt

Q (n, n) says how much each state error costs; R (m, m) how much each input effort costs.
The answer comes from the continuous algebraic Riccati equation (CARE) for P (n, n):

    Aᵀ P + P A - P B R⁻¹ Bᵀ P + Q = 0,        K = R⁻¹ Bᵀ P

scipy.linalg.solve_continuous_are(A, B, Q, R) solves the CARE and returns P.
"""

import numpy as np
import math
from scipy.linalg import solve_continuous_are
from quadsim.controllers.cascade import wrap_angle


def bryson(max_values) -> np.ndarray:
    """Bryson's rule: a diagonal weight matrix from the largest acceptable size of each variable.

    Entry i is 1 / (max_values[i])², so a variable at its largest acceptable size costs 1.

    Args:
        max_values: sequence of k positive numbers, each in the units of its variable
                    (e.g. 0.1 m for a position, 0.2 rad for an angle, 0.05 N for a thrust)

    Returns:
        diagonal matrix, shape (k, k).

    Raises:
        ValueError: if any value is zero or negative.
    """

    k = len(max_values)
    entries = np.empty(k)
    array_values = np.asarray(max_values)

    for i in range(len(max_values)):

        # raise error if one of the values is 0 or negative
        if array_values[i] <= 0:
            raise ValueError("one of the max values is 0 or negative.")

        # calculate all the entries from given max_values
        entry = 1 / (array_values[i])**2
        entries[i] = entry

    # diagonalise entries to form byrson matrix
    bryson_matrix = np.diag(entries)
    return bryson_matrix


def lqr_gain(A: np.ndarray, B: np.ndarray, Q: np.ndarray, R: np.ndarray):
    """The LQR gain for  dx_dot = A dx + B du  with weights Q and R.

    Args:
        A: shape (n, n)
        B: shape (n, m)
        Q: shape (n, n), symmetric, positive semi-definite
        R: shape (m, m), symmetric, positive definite

    Returns:
        (K, P): K shape (m, n), the gain in du = -K dx; P shape (n, n), the CARE solution.
        A, B, Q and R are left unchanged.
    """

    P = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, np.transpose(B) @ P)
    return K, P


class LQRController:
    """Step 6d controller: full-state LQR about hover on the 16-state model.

    Used as controller(t, x) -> omega_cmd, like the PID (quadsim/sim.py calls it at 500 Hz).

    It may use ONLY the measured position x[0:3], angles x[6:9] and rates x[9:12].
    x[3:6] (velocity) and x[12:16] (rotor speeds) hold the TRUE values (the sensor model passes
    them through), so reading them would be cheating. Instead it estimates them:

      - velocity (results.md A5, Amendment 1): difference the measured position and
        low-pass it,
            v_raw = (position - previous position) / dt
            v_hat = v_hat + alpha * (v_raw - v_hat),     alpha = 1 - exp(-dt / velocity_filter_tau)
        (velocity_filter_tau = 0 means alpha = 1: no filter). On the first call there is no
        previous position, so v_hat = 0 (the vehicle starts at rest).

      - rotor speeds: run the motor model  w_dot = (w_cmd - w) / tau  on its OWN last command
        (the clipped one, which is what the motors really got), exactly over one step:
            omega_hat = cmd_prev + (omega_hat - cmd_prev) * exp(-dt / params.motor_time_constant)
        On the first call omega_hat = omega_trim and nothing is propagated.

    Each call:
        1. position, angles, rates from x (see above); position_des, yaw_des = setpoint_fn(t)
        2. update v_hat, then omega_hat (as above)
        3. error state dx, shape (16,):
             position error  = position - position_des, then each axis clipped to
                               +-position_error_max
             velocity error  = v_hat                         (the setpoint is at rest)
             angle error     = angles - [0, 0, yaw_des], with the yaw error wrapped to [-pi, pi)
             rate error      = rates
             rotor error     = omega_hat - omega_trim
           The model was linearised at psi = 0, so the horizontal parts of the position error
           and of v_hat are first rotated into the heading frame by -psi (measured psi), as in
           PositionLoop: [ex, ey] -> [ex cos psi + ey sin psi, -ex sin psi + ey cos psi].
           (Order: clip each axis first, then rotate.)
        4. omega_cmd = omega_trim - K @ dx, clipped to [params.omega_min, params.omega_max]
        5. remember the position and the clipped omega_cmd for the next call

    Integral action (LQI, added 2026-12-20). If K has 19 columns instead of 16, the last 3 are
    for zeta, shape (3,): the integrals of the x, y, z position errors [m s], kept in the
    INERTIAL frame and starting at 0:
        - in dx: append zeta, with its horizontal part rotated by -psi like the position error,
          so dx has shape (19,)
        - AFTER computing omega_cmd (so this call uses the old zeta), update it for next time,
          with two anti-windup rules:
             * if any rotor command was clipped this call, do not integrate at all
             * otherwise, per axis: zeta_i += e_i * dt only if |e_i| <= integral_band
               (e = the clipped inertial-frame position error from step 3)
    With a 16-column K there is no zeta and nothing changes.

    Attributes the tests read: v_hat (3,), omega_hat (4,), zeta (3,).
    """

    def __init__(self, K: np.ndarray, omega_trim: np.ndarray, params, setpoint_fn, dt: float,
                 velocity_filter_tau: float, position_error_max: float,
                 integral_band: float = math.inf):
        """
        Args:
            K:                   LQR gain, shape (4, 16) (tools/lqr_design.py)
            omega_trim:          hover rotor speeds, shape (4,) [rad/s]
            params:              VehicleParams (motor_time_constant, omega_min, omega_max)
            setpoint_fn:         setpoint_fn(t) -> (position_des shape (3,) [m], yaw_des [rad])
            dt:                  controller step [s] (0.002 s at 500 Hz)
            velocity_filter_tau: low-pass time constant for v_hat [s]; 0 means no filter
            position_error_max:  limit on each axis of the position error [m]
            integral_band:       integrate an axis only while |its error| <= this [m]
                                 (LQI only; default: always)
        """
        self.K = K
        self.omega_trim = omega_trim.copy()
        self.params = params
        self.setpoint_fn = setpoint_fn
        self.dt = dt
        self.velocity_filter_tau = velocity_filter_tau
        self.position_error_max = position_error_max

        if self.K.shape[1] == 19:
            self.zeta = np.array([0.0, 0.0, 0.0])
            self.integral_band = integral_band

        self.prev_position = None
        self.cmd_prev = None
        self.v_hat = np.array([0.0, 0.0, 0.0])
        self.omega_hat = self.omega_trim.copy()
        if self.velocity_filter_tau == 0.0:
            self.alpha = 1.0
        else:
            self.alpha = 1 - math.exp(-self.dt / self.velocity_filter_tau)

    def reset(self) -> None:
        """Forget the past: back to the state just after construction."""
        self.prev_position = None
        self.cmd_prev = None
        self.v_hat = np.array([0.0, 0.0, 0.0])
        self.omega_hat = self.omega_trim.copy()
        self.zeta = np.array([0.0, 0.0, 0.0])

    def __call__(self, t: float, x: np.ndarray) -> np.ndarray:
        """One control step. x: measured state, shape (16,), not changed.
        Returns omega_cmd, shape (4,) [rad/s]."""

        # extract states
        position = x[0:3]
        angles = x[6:9]
        psi = angles[-1]
        rates = x[9:12]

        position_des, yaw_des = self.setpoint_fn(t)

        # update v_hat
        if self.prev_position is not None:
            v_raw = (position - self.prev_position) / self.dt
            self.v_hat = self.v_hat + self.alpha * (v_raw - self.v_hat)

        # update omega hat
        if self.cmd_prev is not None:
            self.omega_hat = (self.cmd_prev + (self.omega_hat - self.cmd_prev)
                     * math.exp(-self.dt / self.params.motor_time_constant))

        # error states
        e_pos = np.clip(position - position_des, -self.position_error_max,
                                 self.position_error_max)
        # velocity error = self.v_hat
        angle_error = angles - [0, 0, yaw_des]
        angle_error[-1] = wrap_angle(angle_error[-1])
        rate_error = rates
        rotor_error = self.omega_hat - self.omega_trim

        #rotate position error and v_hat into the heading frame (by −ψ)
        rotation_by_psi = np.array([[np.cos(psi), np.sin(psi), 0],
                                   [-np.sin(psi), np.cos(psi), 0],
                                   [0, 0, 1]])
        position_error = rotation_by_psi @ e_pos
        v_hat_heading = rotation_by_psi @ self.v_hat

        # full error state, shape (16,) or (19,)
        if self.K.shape[1] == 19:
            zeta_rot = rotation_by_psi @ self.zeta
            dx = np.concatenate([position_error, v_hat_heading, angle_error,
                                 rate_error, rotor_error, zeta_rot])
        else:
            dx = np.concatenate([position_error, v_hat_heading, angle_error,
                                 rate_error, rotor_error])

        # calculate omega command and clip
        omega_cmd = self.omega_trim - self.K @ dx
        omega_cmd_clipped = np.clip(omega_cmd,
                            self.params.omega_min, self.params.omega_max)

        if self.K.shape[1] == 19:
            if any(omega_cmd != omega_cmd_clipped) is False:
                self.zeta += np.where(np.abs(e_pos) <= self.integral_band,
                                             e_pos, 0.0) * self.dt

        # remember prev position and omega cmd for next call
        self.prev_position = position.copy()
        self.cmd_prev = omega_cmd_clipped.copy()
        return omega_cmd_clipped