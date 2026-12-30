"""Rigid-body dynamics of the quadrotor (step 1).

Conventions (fixed in step 1; do not change later)
--------------------------------------------------
Units: SI everywhere. Angles in radians.

Inertial frame I: fixed to the ground. x and y horizontal, z UP (gravity is -g along z).

Body frame B: fixed to the vehicle, origin at the centre of mass.
    x forward, y left, z up (out of the top, along the thrust).

        body x (forward)
            ^
            |
   y <------o        z points out of the page (up)
  (left)

Attitude: ZYX Euler angles (phi, theta, psi) = (roll, pitch, yaw).
    Start with B lined up with I, then rotate
      1. by psi   (yaw)   about z,
      2. by theta (pitch) about the NEW y axis,
      3. by phi   (roll)  about the NEWEST x axis.
    With x forward / y left / z up, positive pitch puts the nose DOWN and positive roll
    puts the right side down.

Rotation matrix R = R(phi, theta, psi): turns a body-frame vector into the same vector
written in the inertial frame:   v_I = R @ v_B.

State vector (12,):  [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]
    position (inertial) [m], velocity (inertial) [m/s], Euler angles [rad],
    body angular rates [rad/s].
"""

import numpy as np


def rotation_matrix(phi: float, theta: float, psi: float) -> np.ndarray:
    """Rotation matrix from body frame to inertial frame, ZYX Euler angles.

    Args:
        phi:   roll angle [rad]
        theta: pitch angle [rad]
        psi:   yaw angle [rad]

    Returns:
        R, shape (3, 3), such that v_inertial = R @ v_body.
    """
    rot_by_psi = np.array([[np.cos(psi), -np.sin(psi), 0.0],
                           [np.sin(psi), np.cos(psi), 0.0],
                           [0.0, 0.0, 1.0]])
    rot_by_theta = np.array([[np.cos(theta), 0.0, np.sin(theta)],
                             [0.0, 1.0, 0.0],
                             [-np.sin(theta), 0.0, np.cos(theta)]])
    rot_by_phi = np.array([[1.0, 0.0, 0.0],
                           [0.0, np.cos(phi), -np.sin(phi)],
                           [0.0, np.sin(phi), np.cos(phi)]])

    return rot_by_psi @ rot_by_theta @ rot_by_phi


def euler_rates(phi: float, theta: float, p: float, q: float, r: float) -> np.ndarray:
    """Euler-angle rates from body angular rates (ZYX convention).

    Args:
        phi:   roll angle [rad]
        theta: pitch angle [rad]. Must not be +/-90 deg: the conversion is singular there
               (gimbal lock).
        p, q, r: body angular rates about body x, y, z [rad/s] (what a gyro measures)

    Returns:
        array, shape (3,): [phi_dot, theta_dot, psi_dot] [rad/s]
    """

    E = np.array([[1.0, 0.0, -np.sin(theta)],
                  [0.0, np.cos(phi), np.sin(phi) * np.cos(theta)],
                  [0.0, -np.sin(phi), np.cos(phi) * np.cos(theta)]])

    return np.linalg.solve(E, np.array([p, q, r]))


def state_derivative(t: float, x: np.ndarray, u: np.ndarray, params,
                     wind: np.ndarray | None = None) -> np.ndarray:
    """Time derivative of the 12-element state: the rigid-body equations of motion.

    Args:
        t: time [s]. Not used (the equations don't depend on time directly), but kept so
           this has the standard f(t, x) form that integrators like solve_ivp expect.
        x: state, shape (12,): [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]
        u: inputs, shape (4,): [T, tau_x, tau_y, tau_z]
           T = total thrust along body +z [N]; tau = torque about body x, y, z [N m].
           (Step 2 adds the rotors, which turn motor speeds into this u.)
        params: VehicleParams (quadsim.params); uses params.mass, params.inertia,
                params.gravity, params.linear_drag
        wind: the wind velocity in the inertial frame, shape (3,) in m/s,
              with None meaning still air

    Returns:
        x_dot, shape (12,): [vx, vy, vz, ax, ay, az, phi_dot, theta_dot, psi_dot,
                             p_dot, q_dot, r_dot]

    """
    vx, vy, vz, phi, theta, psi, p, q, r = x[3:]
    T, tau_x, tau_y, tau_z = u
    Rot = rotation_matrix(phi, theta, psi)

    omega = np.array([p, q, r])
    tau = np.array([tau_x, tau_y, tau_z])

    velocity = np.array([vx, vy, vz])

    # Drag
    c = params.linear_drag
    if wind is not None:
        v_rel = velocity - wind     #velocity through wind
    else: 
        v_rel = velocity

    v_rel_B = Rot.T @ v_rel      #into the body frame (R⁻¹ = Rᵀ)
    F_drag_B = -c * v_rel_B    #each axis times its own coefficient
    F_drag_I = Rot @ F_drag_B     #back to the inertial frame

    thrust_inertial = Rot @ np.array([0.0, 0.0, T])   # [N]
    gravity_force = np.array([0.0, 0.0, -params.mass * params.gravity])          # [N]
    acceleration = (thrust_inertial + gravity_force + F_drag_I ) / params.mass

    angle_rates = euler_rates(phi, theta, p, q, r)
    omega_dot = np.linalg.solve(params.inertia, tau - np.cross(omega, params.inertia @ omega))

    return np.concatenate([velocity, acceleration, angle_rates, omega_dot])
