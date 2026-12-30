r"""The full plant (step 2c): rigid body + rotors with motor lag.

Plant state (16,):
    [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r, w1, w2, w3, w4]
     \____ rigid body (12), see dynamics.py _____/ \_ rotor speeds [rad/s] _/

Plant input: commanded rotor speeds omega_cmd, shape (4,) [rad/s] (from inverse_mixer).

plant_derivative has the same f(t, x, u, params) form as state_derivative, so rk4_step can
integrate it unchanged, with omega_cmd in the place of u.
"""

import numpy as np
from quadsim.dynamics import state_derivative
from quadsim.rotors import mixer, motor_derivative, inverse_mixer

def plant_derivative(t: float, x: np.ndarray, omega_cmd: np.ndarray, params, wind: np.ndarray | None = None) -> np.ndarray:
    """Time derivative of the 16-element plant state.

    Args:
        t:         time [s] (not used directly; kept for the f(t, x, u, params) form)
        x:         plant state, shape (16,): rigid-body state (12) then rotor speeds (4)
        omega_cmd: commanded rotor speeds, shape (4,) [rad/s]
        params:    VehicleParams
        wind:      the wind velocity in the inertial frame, shape (3,) in m/s
                   with None meaning still air

    Returns:
        x_dot, shape (16,): the rigid-body derivative (12), driven by the thrust and torques
        the ACTUAL rotor speeds produce, then the rotor-speed derivatives (4).
    """
    # Extract rigid-body state and rotor speeds
    x_body = x[:12]
    omega = x[12:]

    u = mixer(omega, params)  # total thrust and torques from the ACTUAL rotor speeds

    # Compute the rigid-body derivative
    body_dot = state_derivative(t, x_body, u, params, wind)

    # Compute the rotor-speed derivative
    omega_dot = motor_derivative(omega, omega_cmd, params)

    return np.concatenate([body_dot, omega_dot])

def hover_trim(params, position=(0.0, 0.0, 1.0)):
    """The hover trim: the plant state and rotor command where nothing changes.

    Hover = level (phi = theta = psi = 0), at rest (zero velocity and body rates), at
    `position`, with the four rotors at the speed where total thrust equals weight and
    commanded to stay there.

    Args:
        params:   VehicleParams
        position: (x, y, z) [m] to hover at

    Returns:
        (x_trim, omega_trim):
            x_trim:     plant state, shape (16,)
            omega_trim: rotor speed command, shape (4,) [rad/s]
        so that plant_derivative(t, x_trim, omega_trim, params) is zero.
    """

    x_trim = np.zeros(16)

    u = [params.mass * params.gravity, 0.0, 0.0, 0.0]

    omega_hover = inverse_mixer(u, params)

    #[x, y, z, vx, vy, vz, φ, θ, ψ, p, q, r, ω₁, ω₂, ω₃, ω₄]
    x_trim[:3] = position
    x_trim[12:] = omega_hover

    return x_trim, omega_hover
