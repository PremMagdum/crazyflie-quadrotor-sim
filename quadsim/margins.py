"""Loop transfer functions for the gain and phase margins (step 7d; results.md Amendment 3,
item 9).

Where the loop is broken
------------------------
At the PLANT INPUT, in the virtual inputs v = [T, tau_x, tau_y, tau_z]: imagine cutting the
wire that carries ONE of those commands from the controller to the vehicle, injecting a
signal w there, and asking what comes back round the loop. With the convention used here
(negative feedback), the loop transfer function L(s) is

        L(s) = - (what the controller sends on that channel) / w

so the closed loop is stable with margins read from L exactly as in IB (the -180 deg line).
All the other channels stay closed.

The linear plant is the continuous hover model: rigid body with linear drag, motor lag, and
the mixer linearised at the hover trim. Rotor speeds and virtual inputs are related, for small
changes, by
        delta_v = J @ delta_omega,       J = d(mixer)/d(omega) at omega_trim   (4 x 4)

python-control in one paragraph
-------------------------------
    import control
    s = control.tf("s")                    # the Laplace variable, as a transfer function
    G = 1 / (s * (0.1 * s + 1))            # build transfer functions with ordinary algebra
    sys = control.ss(A, B, C, D)           # a state-space system  x' = Ax + Bu, y = Cx + Du
    control.feedback(G, 1)                 # G / (1 + G): close a loop with negative feedback
    control.poles(sys)                     # poles; works on tf and ss
Use NumPy arrays for A, B, C, D. Shapes for one input and one output: B (n, 1), C (1, n),
D (1, 1).
"""

import control
import numpy as np
from quadsim.rotors import mixer_matrix


def virtual_input_matrix(params, omega_trim: np.ndarray) -> np.ndarray:
    """J = d[T, tau_x, tau_y, tau_z] / d[w1, w2, w3, w4] at omega_trim, shape (4, 4).

    Args:
        params:     VehicleParams
        omega_trim: hover rotor speeds, shape (4,) [rad/s]

    Note: quadsim.rotors.mixer_matrix(params) gives M with v = M @ omega**2.
    """

    M = mixer_matrix(params)
    return 2 * M * omega_trim


def lqr_loop(A: np.ndarray, B: np.ndarray, K: np.ndarray, J: np.ndarray,
             channel: int) -> control.StateSpace:
    """L(s) of the LQR, broken at virtual input `channel`, the other three closed.

    Args:
        A, B:    the model the gain was designed on: x' = A x + B delta_omega_cmd,
                 shapes (n, n) and (n, 4). For our LQI design, A_design (19, 19) and
                 B_design (19, 4) from matlab/lqr_design.npz.
        K:       the gain, shape (4, n): delta_omega_cmd = -K x
        J:       virtual_input_matrix(...), shape (4, 4)
        channel: 0 = T, 1 = tau_x, 2 = tau_y, 3 = tau_z

    Returns a single-input single-output control.StateSpace, n states, with
    L(s) = -(controller's virtual command on `channel`) / w, w injected on that channel.

    Steps to think through (on paper first):
      1. The controller's virtual commands are v_c = J @ (-K x). Write that as v_c = -K_v x.
      2. The plant takes rotor commands: delta_omega_cmd = J^-1 @ v, so in virtual inputs
         the plant is x' = A x + B_v v. What is B_v?
      3. Channels other than `channel` are closed: v_j = (v_c)_j. Channel `channel` gets w
         instead. Write x' = (something) x + (something) w.
      4. The output is what the controller sends on `channel`, with the minus sign above.
    """

    K_v = J @ K
    k_c = K_v[channel:channel+1, :]

    B_v = B @ np.linalg.inv(J)
    b_c = B_v[:, channel:channel+1]
    
    A_l = A - B_v @ K_v + b_c @ k_c

    sys = control.ss(A_l, b_c, k_c, 0) 
    return sys


def pid_roll_loop(gains: dict, params, position_loop: bool = True) -> control.TransferFunction:
    """L(s) of the cascaded PID, broken at tau_x.

    Args:
        gains:  load_pid_gains() (uses rate p, attitude phi and, if position_loop, position y)
        params: VehicleParams (uses inertia, motor_time_constant, linear_drag, mass, gravity)
        position_loop: True = position mode (the y position loop is closed round the
                 attitude loop, as in every evaluation scenario); False = attitude mode
                 (the position loops off, as in T1)

    The controller at hover (small angles, psi = 0), every reference set to 0 because a
    loop transfer function does not depend on the references:
        rate loop      tau_x = kp_p * (p_sp - p) - kd_p * dp/dt          (D on measurement)
        attitude loop  p_sp  = k_phi * (phi_des - phi)
        position loop  a_y   = ki_y * integral(0 - y) - kp_y * y - kd_y * dy/dt    (I-PD)
                       phi_des = -a_y / g                (0 if position_loop is False)
    The plant, linearised at hover (as in the 16-state model):
        tau_x actual = tau_x command / (tau_m s + 1)     (motor lag, tau_m = motor_time_constant)
        phi'' = tau_x actual / Ixx,       p = phi'
        y''   = -g phi - (c_y / m) y'     (c_y = linear_drag[1])

    Careful with the D term: it acts on p, not on the rate error. Write the controller in
    terms of phi (and y) and compare with what (kp + kd s)(k_phi + s) would give.
    """

    s = control.tf("s")

    tau_m = params.motor_time_constant
    I_xx = params.inertia[0, 0]
    c_y = params.linear_drag[1]
    m = params.mass

    kp_y, ki_y, kd_y = gains["position"]["y"]
    kp_p, _, kd_p = gains["rate"]["p"]
    k_phi, _, _ = gains["attitude"]["phi"]

    inner = kd_p * s**2 + kp_p * s + kp_p * k_phi      # rate + attitude loops, D on p
    C_y_num = kd_y * s**2 + kp_y * s + ki_y            # position I-PD numerator
    a = c_y / m

    # build transfer functions with ordinary algebra
    if position_loop:
        L =  ((inner * s**2 * (s + a) + kp_p * k_phi * C_y_num)
              / (I_xx * s**4 * (s + a) * (tau_m * s + 1)))
    else: 
        L = inner / (I_xx * s**2 * (tau_m * s + 1))

    return L


def pid_yaw_loop(gains: dict, params) -> control.TransferFunction:
    """L(s) of the cascaded PID, broken at tau_z. Same structure as the attitude-mode roll
    loop, with the rate r gains, attitude psi gain and Izz:
        tau_z = kp_r * (r_sp - r) - kd_r * dr/dt,    r_sp = k_psi * (psi_des - psi)
        tau_z actual = tau_z command / (tau_m s + 1),    psi'' = tau_z actual / Izz
    """

    s = control.tf("s")

    I_zz = params.inertia[2, 2]
    tau_m = params.motor_time_constant

    k_psi, _, _ = gains["attitude"]["psi"]
    kp_r, _, kd_r = gains["rate"]["r"]

    L = (kd_r * s**2 + kp_r * s + kp_r * k_psi) / (I_zz * s**2 * (tau_m * s + 1))
    return L


def pid_altitude_loop(gains: dict, params) -> control.TransferFunction:
    """L(s) of the PID altitude loop, broken at T.
        a_z = ki_z * integral(0 - z) - kp_z * z - kd_z * dz/dt          (I-PD)
        T command = m (g + a_z)   at hover (tilt factor 1), so delta_T = m a_z
        T actual = T command / (tau_m s + 1)  (as a change from hover)
        z'' = delta_T actual / m - (c_z / m) z'     (c_z = linear_drag[2])
    """

    s = control.tf("s")

    tau_m = params.motor_time_constant
    c_z = params.linear_drag[2]
    m = params.mass

    kp_z, ki_z, kd_z = gains["altitude"]

    L = (kd_z * s**2 + kp_z * s + ki_z) / (s**2 * (s + c_z/m) * (tau_m * s + 1))
    return L
