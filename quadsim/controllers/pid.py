"""A single-axis PID controller (step 4a). Every loop of the cascade reuses this class.

One PID object controls ONE signal (e.g. roll rate p). It is called once per control step
(every dt seconds, 500 Hz here) and returns one number, the loop's output.

    error  e = setpoint - measurement

    output u = kp * e                     proportional: push back in proportion to the error
             + ki * integral              integral:     remove steady-state error
             - kd * d(measurement)/dt     derivative:   damping, taken from the MEASUREMENT

Rules this class must follow (the tests in tests/test_pid.py check each one):

1. Integral, rectangle rule, updated BEFORE the output is computed:
       integral = integral + e * dt
   so after n calls with a constant error e, the I part of the output is ki * e * n * dt.

2. Derivative on measurement (no "derivative kick"):
       d(measurement)/dt ~ (measurement - previous measurement) / dt
   On the FIRST call after construction or reset() there is no previous measurement, so the
   derivative is taken as 0. A step in the setpoint must not change the D part at all.

3. Output limits: the returned value is clipped to [out_min, out_max].

4. Anti-windup by clamping (conditional integration): do NOT add e * dt to the integral when
   the output is saturated AND the error would push it further into saturation
   (output above out_max with e > 0, or below out_min with e < 0). Integrating in the
   direction that brings the output back out of saturation is always allowed.

Units: whatever the loop uses. For the roll-rate loop, e is in rad/s and the output is a
torque in N m, so kp is in N m per (rad/s). State the units when creating each loop.
"""

import math


class PID:
    """Single-axis PID with derivative on measurement, output clipping and clamping
    anti-windup.

    Attributes kept between calls:
        integral:          running integral of the error [error unit * s], starts at 0.0
        prev_measurement:  measurement from the previous call, or None before the first call
    """

    def __init__(self, kp: float, ki: float, kd: float, dt: float,
                 out_min: float = -math.inf, out_max: float = math.inf, 
                 p_on_measurement: bool = False):
        """
        Args:
            kp, ki, kd:         gains (all >= 0)
            dt:                 time between calls [s] 
                                (the controller step, 0.002 s at 500 Hz)
            out_min, out_max:   output limits; default no limit
            p_on_measurement:   set to make proportional control act on measurement and not
                                error (i.e. use I-PD instead of PID)
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.out_min = out_min
        self.out_max = out_max
        self.integral = 0.0
        self.prev_measurement = None
        self.p_on_measurement = p_on_measurement

        if p_on_measurement and (ki == 0.0 or ki == None):
            raise ValueError("k_i cannot be zero")

    def reset(self) -> None:
        """Forget the past: integral back to 0.0, prev_measurement back to None."""

        self.integral = 0.0
        self.prev_measurement = None
        
    def update(self, setpoint: float, measurement: float) -> float:
        """One control step: return the output u (a float) and update the stored state.

        Args:
            setpoint:    desired value of the signal
            measurement: measured value of the signal at this control instant

        Returns:
            u, clipped to [out_min, out_max]
        """

        e = setpoint - measurement

        # ensure bumpless start on the first call if I-PD is used
        if self.p_on_measurement and self.prev_measurement is None:
            self.integral = self.kp * measurement / self.ki
        integral_mag = self.integral + e * self.dt
  
        if self.prev_measurement is None:
            d = 0.0
        else:
            d = (measurement - self.prev_measurement) / self.dt

        # make kp act on measurement if I-PD is being used
        if self.p_on_measurement:
            u = -self.kp * measurement + self.ki * integral_mag - self.kd * d
        else:
            u = self.kp * e + self.ki * integral_mag - self.kd * d
        u = min(max(u, self.out_min), self.out_max)

        #above out_max with e > 0, or below out_min with e < 0
        if not ( (u >= self.out_max and e>0) or (u <= self.out_min and e<0)):
            self.integral += e * self.dt

        self.prev_measurement = measurement
        return u
