r"""Rotors, motors and the mixer (step 2).

Rotor layout (X configuration), seen from ABOVE, body x forward, y left, z up (out of page):

                 x (forward)
                 ^
       4 (CW)    |    1 (CCW)
           \     |     /
            \    |    /
   y <-------- centre
  (left)    /         \
           /           \
       3 (CCW)        2 (CW)

    Rotor   position (x, y) in the body frame     spin seen from above
      1     front-right  (+d, -d)                 counter-clockwise (CCW)
      2     rear-right   (-d, -d)                 clockwise (CW)
      3     rear-left    (-d, +d)                 counter-clockwise (CCW)
      4     front-left   (+d, +d)                 clockwise (CW)

    d = params.moment_arm_xy (0.03253 m): each rotor is d from both the body x and y axes.
    Diagonal pairs spin the same way, so with all four at the same speed the drag torques
    cancel. (This numbering is our own convention for the simulator.)

Each rotor i, spinning at omega_i [rad/s]:
    thrust      T_i = k_T * omega_i^2    along body +z                      [N]
    drag torque Q_i = k_Q * omega_i^2    about body z, OPPOSITE to the rotor's spin   [N m]
"""

import numpy as np


def mixer_matrix(params) -> np.ndarray:
    """The 4x4 matrix M with  [T, tau_x, tau_y, tau_z] = M @ [w1^2, w2^2, w3^2, w4^2].

    Args:
        params: VehicleParams (uses k_thrust, k_torque, moment_arm_xy)

    Returns:
        M, shape (4, 4). Row 0: total thrust [N]; rows 1-3: body torques [N m].
        Column i: the effect of rotor i+1 (rotors are numbered 1-4, columns 0-3).
    """

    k_T = params.k_thrust
    k_Q = params.k_torque
    d_k_T = params.moment_arm_xy * k_T

    M = np.array([[k_T, k_T, k_T, k_T],      #thrust
                 [-d_k_T, -d_k_T, d_k_T, d_k_T],       #torque about body x
                 [-d_k_T, d_k_T, d_k_T, -d_k_T],     #torque about body y
                 [-k_Q, k_Q, -k_Q, k_Q]])        #torque about body z
     
    return M


def mixer(omega: np.ndarray, params) -> np.ndarray:
    """Rotor speeds -> total thrust and body torques.

    Args:
        omega:  rotor speeds [w1, w2, w3, w4], shape (4,) [rad/s]
        params: VehicleParams

    Returns:
        u = [T, tau_x, tau_y, tau_z], shape (4,) [N, N m], the input to state_derivative.
    """

    return mixer_matrix(params) @ omega**2


def inverse_mixer(u: np.ndarray, params) -> np.ndarray:
    """Desired thrust and torques -> rotor speed commands, with saturation.

    Solves  M @ omega^2 = u  for omega^2, then clips each rotor to what the motors can do.
    If clipping happens, the rotors will NOT produce exactly u (the actuators are saturated).

    Args:
        u:      desired [total T, tau_x, tau_y, tau_z], shape (4,) [N, N m]
        params: VehicleParams (uses the mixer coefficients and omega_min, omega_max)

    Returns:
        omega, shape (4,) [rad/s], every element in [params.omega_min, params.omega_max].
    """

    omega_squared = np.linalg.solve(mixer_matrix(params), u)
    omega_squared = np.clip(omega_squared, params.omega_min**2, params.omega_max**2)
    return np.sqrt(omega_squared)


def motor_derivative(omega: np.ndarray, omega_cmd: np.ndarray, params) -> np.ndarray:
    """First-order motor lag: how fast each rotor's speed changes.

        omega_dot_i = (omega_cmd_i - omega_i) / tau

    Args:
        omega:     actual rotor speeds, shape (4,) [rad/s]
        omega_cmd: commanded rotor speeds (from inverse_mixer), shape (4,) [rad/s]
        params:    VehicleParams (uses motor_time_constant, tau [s])

    Returns:
        omega_dot, shape (4,) [rad/s^2]
    """

    return (omega_cmd - omega) / params.motor_time_constant
