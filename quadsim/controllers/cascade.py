"""The cascaded PID controller (step 4), built from the inside out.

    position loop -> attitude loop -> RATE LOOP -> inverse mixer -> rotor commands
                                      (step 4c)

Step 4c: the body-rate loop. It is the innermost loop. It takes the desired body rates
(p, q, r) and the measured ones, and returns the body torques that should fix the error.
Three independent PID objects do the work, one per axis:

    tau_x = PID_p.update(p_des, p)      roll rate  -> torque about body x
    tau_y = PID_q.update(q_des, q)      pitch rate -> torque about body y
    tau_z = PID_r.update(r_des, r)      yaw rate   -> torque about body z

Units: rates in rad/s, torques in N m, so each kp is in N m per (rad/s).
"""

import math

import numpy as np

from quadsim.controllers.pid import PID
from quadsim.rotors import inverse_mixer


class RateLoop:
    """Body-rate loop: three single-axis PIDs, one each for p, q and r.

    Attributes (set in __init__):
        pids: 3 PID objects; p_PID, q_PID and r_PID
    """


    def __init__(self, gains: dict, dt: float, torque_max=(math.inf, math.inf, math.inf)):
        """
        Args:
            gains:      {"p": (kp, ki, kd), "q": (kp, ki, kd), "r": (kp, ki, kd)}
                        kp in N m/(rad/s), ki in N m/rad, kd in N m/(rad/s^2)
            dt:         controller step [s] (0.002 s at 500 Hz)
            torque_max: (3,) torque limits [N m] for x, y, z; each PID output is clipped to
                        [-torque_max[i], +torque_max[i]]. Default: no limit.                         
        """

        self.p_gain = np.array(gains["p"])
        self.q_gain = np.array(gains["q"])
        self.r_gain = np.array(gains["r"])
        self.dt = dt
        self.torque_max = torque_max

        #PIDS
        kp_p, ki_p, kd_p = self.p_gain
        kp_q, ki_q, kd_q = self.q_gain
        kp_r, ki_r, kd_r = self.r_gain

        self.p_PID = PID(kp_p, ki_p, kd_p, self.dt, -self.torque_max[0],
                         self.torque_max[0])
        self.q_PID = PID(kp_q, ki_q, kd_q, self.dt, -self.torque_max[1],
                         self.torque_max[1])
        self.r_PID = PID(kp_r, ki_r, kd_r, self.dt, -self.torque_max[2],
                         self.torque_max[2])

    def reset(self) -> None:
        """Reset all three PIDs."""
        self.p_PID.reset()
        self.q_PID.reset()
        self.r_PID.reset()

    def update(self, rate_setpoint: np.ndarray, rates: np.ndarray) -> np.ndarray:
        """One control step.

        Args:
            rate_setpoint: desired [p, q, r], shape (3,) [rad/s]
            rates:         measured [p, q, r], shape (3,) [rad/s] (state x[9:12])

        Returns:
            torques [tau_x, tau_y, tau_z], shape (3,) numpy array [N m]
        """

        output = np.array([self.p_PID.update(rate_setpoint[0], rates[0]),
                            self.q_PID.update(rate_setpoint[1], rates[1]),
                            self.r_PID.update(rate_setpoint[2], rates[2])
                            ])

        return output 


class RateModeController:
    """Step 4c diagnostic controller: the rate loop on its own, with hover thrust.

    This is NOT the final cascade. It exists so the rate loop can be tested and tuned in the
    closed loop before the attitude loop is put around it. Each control step:

        1. rates          = the measured body rates, from the state x[9:12]
        2. rate setpoint  = self.rate_setpoint_fn(t), shape (3,) [rad/s]
        3. torques        = the rate loop's output, shape (3,) [N m]
        4. thrust T       = m * g  (the hover thrust; fine for a short diagnostic run)
        5. omega_cmd      = inverse_mixer([T, tau_x, tau_y, tau_z], params)

    It is used like a function, controller(t, x), because it defines __call__: that is
    the interface quadsim/sim.py's simulate() expects.
    """

    def __init__(self, rate_loop: RateLoop, params, rate_setpoint_fn):
        """
        Args:
            rate_loop:        a RateLoop (it keeps the PID state between calls)
            params:           VehicleParams (uses mass, gravity and the mixer values)
            rate_setpoint_fn: a function of time, rate_setpoint_fn(t) -> desired
                              [p, q, r], shape (3,) [rad/s]
        """
        self.rate_loop = rate_loop
        self.params = params
        self.rate_setpoint_fn = rate_setpoint_fn

    def __call__(self, t: float, x: np.ndarray) -> np.ndarray:
        """One control step.

        Args:
            t: time of the control instant [s]
            x: plant state, shape (16,)

        Returns:
            omega_cmd, shape (4,) [rad/s]
        """

        rates = x[9:12]
        rate_setpoint = self.rate_setpoint_fn(t)

        tau_x, tau_y, tau_z = self.rate_loop.update(rate_setpoint, rates)
        T = self.params.mass * self.params.gravity

        omega_cmd = inverse_mixer([T, tau_x, tau_y, tau_z], self.params)
        return omega_cmd


# ---------------------------------------------------------------------------------------------
# Step 4d: the attitude loop. The tests are in
# tests/test_attitude_loop.py.
# ---------------------------------------------------------------------------------------------

def wrap_angle(a: float) -> float:
    """Wrap an angle into the range [-pi, pi) [rad].

    Examples: wrap_angle(3*pi/2) = -pi/2, wrap_angle(2*pi + 0.1) = 0.1.
    Used for the yaw error, so the vehicle always turns the short way round.

    Args:
        a: angle [rad], any size
    Returns:
        the same direction, as an angle in [-pi, pi) [rad]
    """

    return (a + np.pi) % (2 * np.pi) - np.pi


class AttitudeLoop:
    """Attitude loop: three single-axis PIDs that turn angle errors into body-rate setpoints.

        p_des = PID_phi.update(phi_des, phi)          roll angle  -> roll rate setpoint
        q_des = PID_theta.update(theta_des, theta)    pitch angle -> pitch rate setpoint
        r_des = PID_psi.update(psi_des, psi)          yaw angle   -> yaw rate setpoint

    Its output is the RateLoop's input. Units: angles in rad, rates in rad/s, so each kp is in
    (rad/s) per rad = 1/s.

    Small-angle mapping: this treats p, q, r as the rates of phi, theta, psi. That is exact
    at hover and close for the small angles of steps 4-7 (the exact link is euler_rates() in
    quadsim/dynamics.py). Write it in the limitations.

    Yaw: the error psi_des - psi must be WRAPPED (wrap_angle) so that 179 deg -> -179 deg is a
    2 deg turn, not 358 deg. Roll and pitch stay small, so they are not wrapped.
    """

    def __init__(self, gains: dict, dt: float, rate_max=(math.inf, math.inf, math.inf)):
        """
        Args:
            gains:    {"phi": (kp, ki, kd), "theta": (kp, ki, kd), "psi": (kp, ki, kd)}
                      kp in 1/s, ki in 1/s^2, kd dimensionless
            dt:       controller step [s] (0.002 s at 500 Hz)
            rate_max: (3,) limits on the rate setpoints [rad/s] for p, q, r; each PID output
                      is clipped to [-rate_max[i], +rate_max[i]]. Default: no limit.                    
        """
        self.phi_gain = np.array(gains["phi"])
        self.theta_gain = np.array(gains["theta"])
        self.psi_gain = np.array(gains["psi"])
        self.dt = dt
        self.rate_max = rate_max

        #PIDS
        kp_phi, ki_phi, kd_phi = self.phi_gain
        kp_theta, ki_theta, kd_theta = self.theta_gain
        kp_psi, ki_psi, kd_psi = self.psi_gain

        self.phi_PID = PID(kp_phi, ki_phi, kd_phi, self.dt, -self.rate_max[0],
                           self.rate_max[0])
        self.theta_PID = PID(kp_theta, ki_theta, kd_theta, self.dt, -self.rate_max[1],
                             self.rate_max[1])
        self.psi_PID = PID(kp_psi, ki_psi, kd_psi, self.dt, -self.rate_max[2],
                           self.rate_max[2])

    def reset(self) -> None:
        """Reset all three PIDs."""

        self.phi_PID.reset()
        self.theta_PID.reset()
        self.psi_PID.reset()

    def update(self, attitude_setpoint: np.ndarray, angles: np.ndarray) -> np.ndarray:
        """One control step.

        Args:
            attitude_setpoint: desired [phi, theta, psi], shape (3,) [rad]
            angles:            measured [phi, theta, psi], shape (3,) [rad] (state x[6:9]);
                               psi may be outside [-pi, pi) after several turns
        Returns:
            rate setpoint [p, q, r], shape (3,) numpy array [rad/s]
        Must not change attitude_setpoint or angles.
        """

        psi_error = attitude_setpoint[2] - angles[2]
        attitude_setpoint_psi = wrap_angle(psi_error) + angles[2]

        output = np.array([self.phi_PID.update(attitude_setpoint[0], angles[0]),
                            self.theta_PID.update(attitude_setpoint[1], angles[1]),
                            self.psi_PID.update(attitude_setpoint_psi, angles[2])
                            ])

        return output


class AttitudeModeController:
    """Step 4d controller: attitude loop -> rate loop -> inverse mixer, with hover thrust.

    Used for the attitude-mode scenarios T1-T3 (the position loops are not built yet). Each
    control step:

        1. angles         = the measured [phi, theta, psi], from the state x[6:9]
        2. rates          = the measured [p, q, r], from the state x[9:12]
        3. attitude setpoint = self.attitude_setpoint_fn(t), shape (3,) [rad]
        4. rate setpoint  = the attitude loop's output, shape (3,) [rad/s]
        5. torques        = the rate loop's output, shape (3,) [N m]
        6. thrust T       = m * g  (hover thrust; the altitude loop comes in step 4e)
        7. omega_cmd      = inverse_mixer([T, tau_x, tau_y, tau_z], params)

    Like RateModeController, it is used as controller(t, x) because it defines __call__.
    """

    def __init__(self, attitude_loop: AttitudeLoop, rate_loop: RateLoop, params,
                 attitude_setpoint_fn):
        """
        Args:
            attitude_loop:        an AttitudeLoop (keeps its PID state between calls)
            rate_loop:            a RateLoop (keeps its PID state between calls)
            params:               VehicleParams (uses mass, gravity and the mixer values)
            attitude_setpoint_fn: a function of time, attitude_setpoint_fn(t) -> desired
                                  [phi, theta, psi], shape (3,) [rad]
        """
        self.attitude_loop = attitude_loop
        self.params = params
        self.attitude_setpoint_fn = attitude_setpoint_fn
        self.rate_loop = rate_loop

    def __call__(self, t: float, x: np.ndarray) -> np.ndarray:
        """One control step.

        Args:
            t: time of the control instant [s]
            x: plant state, shape (16,). Must not be changed.

        Returns:
            omega_cmd, shape (4,) [rad/s]
        """
        
        rates = x[9:12]
        attitude = x[6:9]
        attitude_setpoint = self.attitude_setpoint_fn(t)

        rate_setpoint = self.attitude_loop.update(attitude_setpoint, attitude)
        tau_x, tau_y, tau_z = self.rate_loop.update(rate_setpoint, rates)
        
        T = self.params.mass * self.params.gravity
        omega_cmd = inverse_mixer([T, tau_x, tau_y, tau_z], self.params)
        return omega_cmd



# ---------------------------------------------------------------------------------------------
# Step 4e: the altitude loop. The tests are in
# tests/test_altitude_loop.py.
# ---------------------------------------------------------------------------------------------

class AltitudeLoop:
    """Altitude loop: height error -> desired vertical acceleration -> total thrust T.

    Two stages each control step:

        1. a_z_des = PID_z.update(z_des, z)                    [m/s^2], clipped to +-accel_max
        2. T       = m (g + a_z_des) / (cos(phi) cos(theta))    tilt compensation [N]

    Stage 2: only the part T cos(phi) cos(theta) of the thrust points up (z-up frame), so
    to get the vertical acceleration a_z_des while tilted the thrust must be divided by
    cos(phi) cos(theta). Two guards:
        - the product cos(phi) cos(theta) is floored at cos_min, so a large tilt cannot ask
          for a huge (or, past 90 deg, negative) thrust;
        - T is clipped to [0, T_max], where T_max = 4 k_T omega_max^2 (all rotors flat out).

    Units: z in m, a_z_des in m/s^2, so kp is in 1/s^2, ki in 1/s^3, kd in 1/s.
    The m g part is a FEEDFORWARD: at the setpoint and level, T = m g with zero error.
    """

    def __init__(self, gains, dt: float, params, accel_max: float = math.inf,
                 cos_min: float = 0.5, p_on_measurement: bool = False):
        """
        Args:
            gains:     (kp, ki, kd) for z. kp [1/s^2], ki [1/s^3], kd [1/s]
            dt:        controller step [s] (0.002 s at 500 Hz)
            params:    VehicleParams (uses mass, gravity, k_thrust, omega_max)
            accel_max: limit on |a_z_des| [m/s^2]; the PID output is clipped to
                       [-accel_max, +accel_max]. Default: no limit.
            cos_min:   floor on cos(phi) cos(theta) in the tilt compensation (0.5 = 60 deg
                       of tilt from vertical)
            p_on_measurement:   set true to make proportional control act on measurement and not
                                error (i.e. use I-PD instead of PID)                        
        """
        kp, ki, kd = gains
        self.z_PID = PID(kp, ki, kd, dt, -accel_max, accel_max, p_on_measurement)
        self.params = params
        self.cos_min = cos_min
        self.thrust_max = 4 * params.k_thrust * params.omega_max ** 2   # [N]

    def reset(self) -> None:
        """Reset the z PID."""
        self.z_PID.reset()

    def update(self, z_setpoint: float, z: float, phi: float, theta: float) -> float:
        """One control step.

        Args:
            z_setpoint: desired height [m]
            z:          measured height [m] (state x[2])
            phi, theta: measured roll and pitch [rad] (state x[6], x[7])

        Returns:
            total thrust T [N], a float in [0, self.thrust_max]
        """

        a_z_des = self.z_PID.update(z_setpoint, z)

        #parameters
        m = self.params.mass
        g = self.params.gravity

        #calculate thrust
        tilt = np.cos(phi) * np.cos(theta)
        vert_factor = max(tilt, self.cos_min)
        thrust = m * (g + a_z_des) / vert_factor

        return max(min(thrust, self.thrust_max), 0.0)


class AltitudeModeController:
    """Step 4e controller: altitude loop + attitude loop -> rate loop -> inverse mixer.

    Used for T4 (altitude step) until the horizontal position loop exists (step 4f): x and
    y are NOT controlled; roll and pitch are held at the setpoint from setpoint_fn (level for
    T4). Each control step:

        1. z, angles, rates  = the measured x[2], x[6:9], x[9:12]
        2. z_des, attitude_des = self.setpoint_fn(t)       [m], shape (3,) [rad]
        3. thrust T          = the altitude loop's output (uses the measured phi, theta
                               for the tilt compensation) [N]
        4. rate setpoint     = the attitude loop's output, shape (3,) [rad/s]
        5. torques           = the rate loop's output, shape (3,) [N m]
        6. omega_cmd         = inverse_mixer([T, tau_x, tau_y, tau_z], params)

    Like AttitudeModeController, it is used as controller(t, x) because it defines __call__.
    """

    def __init__(self, altitude_loop: AltitudeLoop, attitude_loop: AttitudeLoop,
                 rate_loop: RateLoop, params, setpoint_fn):
        """
        Args:
            altitude_loop: an AltitudeLoop (keeps its PID state between calls)
            attitude_loop: an AttitudeLoop
            rate_loop:     a RateLoop
            params:        VehicleParams (used by the inverse mixer)
            setpoint_fn:   a function of time, setpoint_fn(t) -> (z_des, attitude_des):
                           z_des a float [m], attitude_des shape (3,) [phi, theta, psi] [rad]                        
        """
        self.altitude_loop = altitude_loop
        self.attitude_loop = attitude_loop
        self.rate_loop = rate_loop
        self.params = params
        self.setpoint_fn = setpoint_fn

    def __call__(self, t: float, x: np.ndarray) -> np.ndarray:
        """One control step.

        Args:
            t: time of the control instant [s]
            x: plant state, shape (16,). Must not be changed.

        Returns:
            omega_cmd, shape (4,) [rad/s]
        """

        rates = x[9:12]
        attitude = x[6:9]
        altitude = x[2]
        phi, theta = x[6:8]
        altitude_setpoint, attitude_setpoint = self.setpoint_fn(t)

        #attitude loop --> rate setpoint
        rate_setpoint = self.attitude_loop.update(attitude_setpoint, attitude)

        #rate loop --> tau
        tau_x, tau_y, tau_z = self.rate_loop.update(rate_setpoint, rates)

        #altitude loop --> thrust
        T = self.altitude_loop.update(altitude_setpoint, altitude, phi, theta)

        omega_cmd = inverse_mixer([T, tau_x, tau_y, tau_z], self.params)
        return omega_cmd


# ---------------------------------------------------------------------------------------------
# Step 4f: the horizontal position loop. The tests are in tests/test_position_loop.py and
# tests/test_position_mode.py.
# ---------------------------------------------------------------------------------------------

class PositionLoop:
    """Horizontal position loop: x, y errors -> desired horizontal accelerations -> desired
    roll and pitch.

    Two stages each control step:

        1. a_x_des = PID_x.update(x_des, x)        [m/s^2], each clipped to +-accel_max
           a_y_des = PID_y.update(y_des, y)
        2. small-angle mapping: the roll and pitch that tilt the thrust so that its
           horizontal part gives (a_x_des, a_y_des). It depends on the MEASURED yaw psi,
           because roll and pitch tilt the thrust along the body axes, and the body axes
           turn with psi. Each angle is then clipped to +-tilt_max.

    Small-angle mapping: uses g as the thrust per unit mass (exact at hover, close for small
    tilts and small vertical accelerations). Write it in the limitations.

    Units: positions in m, accelerations in m/s^2, so kp is in 1/s^2, ki in 1/s^3, kd in 1/s.
    """

    def __init__(self, gains: dict, dt: float, params, accel_max: float = math.inf,
                 tilt_max: float = math.radians(30.0), p_on_measurement: bool = False):
        """
        Args:
            gains:     {"x": (kp, ki, kd), "y": (kp, ki, kd)}
                       kp [1/s^2], ki [1/s^3], kd [1/s]
            dt:        controller step [s] (0.002 s at 500 Hz)
            params:    VehicleParams (uses gravity)
            accel_max: limit on |a_x_des| and on |a_y_des| [m/s^2]; each PID output is
                       clipped to [-accel_max, +accel_max]. Default: no limit.
            tilt_max:  limit on |phi_des| and on |theta_des| [rad]. Default 30 deg.
            p_on_measurement:   set true to make proportional control act on measurement and not
                                error (i.e. use I-PD instead of PID)
        """
        kp_x, ki_x, kd_x = gains["x"]
        kp_y, ki_y, kd_y = gains["y"]
        self.x_PID = PID(kp_x, ki_x, kd_x, dt, -accel_max, accel_max, p_on_measurement)
        self.y_PID = PID(kp_y, ki_y, kd_y, dt, -accel_max, accel_max, p_on_measurement)
        self.params = params
        self.tilt_max = tilt_max

    def reset(self) -> None:
        """Reset both PIDs."""
        self.x_PID.reset()
        self.y_PID.reset()

    def update(self, xy_setpoint: np.ndarray, xy: np.ndarray, psi: float) -> np.ndarray:
        """One control step.

        Args:
            xy_setpoint: desired [x, y], shape (2,) [m]
            xy:          measured [x, y], shape (2,) [m] (state x[0:2])
            psi:         measured yaw [rad] (state x[8])

        Returns:
            [phi_des, theta_des], shape (2,) numpy array [rad], each in [-tilt_max, tilt_max]
        Must not change xy_setpoint or xy.
        """

        #PID gives a_xy_des = a_x_des, a_y_des
        a_xy_des = np.array([self.x_PID.update(xy_setpoint[0], xy[0]),
                            self.y_PID.update(xy_setpoint[1], xy[1]),
                            ])

        g = self.params.gravity

        #rotate a_x_des, a_y_des into the heading frame (by −ψ)
        rotation_by_psi = np.array([[np.cos(psi), np.sin(psi)],
                                   [-np.sin(psi), np.cos(psi)]])
        rot_x_des, rot_y_des = rotation_by_psi @ a_xy_des

        #small angle mapping: a_x_des, a_y_des --> phi_des, theta_des
        output = np.array([- rot_y_des / g, rot_x_des / g])

        #clip
        clipped_output = np.clip(output, -self.tilt_max, self.tilt_max)
        return clipped_output


class PositionModeController:
    """Step 4f controller: the full cascade.

        position loop (x, y) -> attitude loop -> rate loop -> inverse mixer
        altitude loop (z)    -> thrust T ------------------------^

    Used for T5 and every later position-mode scenario. Each control step:

        1. position, angles, rates = the measured x[0:3], x[6:9], x[9:12]
        2. position_des, yaw_des   = self.setpoint_fn(t)       shape (3,) [m], float [rad]
        3. phi_des, theta_des      = the position loop's output (uses the measured yaw)
        4. attitude setpoint       = [phi_des, theta_des, yaw_des]
        5. thrust T                = the altitude loop's output [N]
        6. rate setpoint, torques  = the attitude loop, then the rate loop
        7. omega_cmd               = inverse_mixer([T, tau_x, tau_y, tau_z], params)

    Used as controller(t, x) because it defines __call__.
    """

    def __init__(self, position_loop: PositionLoop, altitude_loop: AltitudeLoop,
                 attitude_loop: AttitudeLoop, rate_loop: RateLoop, params, setpoint_fn):
        """
        Args:
            position_loop, altitude_loop, attitude_loop, rate_loop: the four loops (each
                           keeps its own PID state between calls)
            params:        VehicleParams (used by the inverse mixer)
            setpoint_fn:   a function of time, setpoint_fn(t) -> (position_des, yaw_des):
                           position_des shape (3,) [m], yaw_des a float [rad]
        """
        self.position_loop = position_loop
        self.altitude_loop = altitude_loop
        self.attitude_loop = attitude_loop
        self.rate_loop = rate_loop
        self.params = params
        self.setpoint_fn = setpoint_fn

    def __call__(self, t: float, x: np.ndarray) -> np.ndarray:
        """One control step.

        Args:
            t: time of the control instant [s]
            x: plant state, shape (16,). Must not be changed.

        Returns:
            omega_cmd, shape (4,) [rad/s]
        """
        #obtain from plant
        xy = x[0:2]
        altitude = x[2]
        phi, theta, yaw = x[6:9]
        attitude = np.array([phi, theta, yaw])
        rates = x[9:12]

        #setpoints
        position_des, yaw_des = self.setpoint_fn(t)
        xy_setpoint = position_des[0:2]
        altitude_setpoint = position_des[2]

        #position loop --> attitude setpoint
        phi_des, theta_des = self.position_loop.update(xy_setpoint, xy, yaw)
        attitude_setpoint = np.array([phi_des, theta_des, yaw_des])

        #attitude loop --> rate setpoint
        rate_setpoint = self.attitude_loop.update(attitude_setpoint, attitude)

        #rate loop --> tau
        tau_x, tau_y, tau_z = self.rate_loop.update(rate_setpoint, rates)

        #altitude loop --> thrust
        T = self.altitude_loop.update(altitude_setpoint, altitude, phi, theta)

        omega_cmd = inverse_mixer([T, tau_x, tau_y, tau_z], self.params)
        return omega_cmd
