"""The main simulation loop (step 3a): physics at one rate, controller at a slower rate.

    physics step   dt_physics = 0.001 s  (1 kHz, RK4 on the 16-state plant)
    control step   dt_control = 0.002 s  (500 Hz, results.md A0)

The controller is called only at control instants t = 0, dt_control, 2*dt_control, ...
Its output (the rotor speed command) is then HELD CONSTANT until the next control instant:
this is the zero-order hold. Between control instants the physics keeps stepping with the
held command.

The controller is any callable with the form

    omega_cmd = controller(t, x)

    t:         time of the control instant [s]
    x:         plant state at that time, shape (16,) (perfect sensing for now; sensors
               go in between in step 5)
    omega_cmd: rotor speed command, shape (4,) [rad/s]

It can be a plain function or an object with a __call__ method (the PID in step 4 needs to
remember its integrators between calls, so it will be an object).
"""

import numpy as np

from quadsim.integrator import rk4_step
from quadsim.plant import plant_derivative


def simulate(x0, controller, params, t_end, dt_physics=0.001, dt_control=0.002,
             wind: np.ndarray | None = None, sensor=None, delay: float = 0.0):
    """Run the closed loop from x0 for t_end seconds.

    Args:
        x0:         initial plant state, shape (16,). Must NOT be changed by this function.
        controller: callable, controller(t, x) -> omega_cmd, shape (4,) [rad/s]
        params:     VehicleParams
        t_end:      run length [s]; the number of physics steps is round(t_end / dt_physics)
        dt_physics: RK4 step [s]
        dt_control: time between controller calls [s]; must be a whole number of physics
                    steps, otherwise raise ValueError
        wind:       the wind velocity in the inertial frame, shape (n, 3) in m/s,
                    with None meaning still air
        sensor:     callable sensor(x) -> x_meas, shape (16,),
                    called at each control instant; None means perfect sensing.
        delay:      [s] time between a control instant and its command reaching the motors
                    (step 10). 0 means at once, exactly as before. The command computed at
                    control instant t_k is applied from t_k + delay until the next command
                    arrives, dt_control later. The controller is still called at the same
                    instants with the same (undelayed) state, and is not told about the delay.
                    Until the first command arrives, the rotors are commanded to keep the
                    speeds they start with, x0[12:16].
                    Must be zero or a positive whole number of physics steps (it need not be a
                    whole number of control steps, and it may be longer than one), otherwise
                    raise ValueError.

    Returns:
        (times, states, commands):
            times:    shape (n + 1,) [s], times[i] = i * dt_physics, from 0 to t_end
            states:   shape (n + 1, 16), states[i] = plant state at times[i]
            commands: shape (n, 4) [rad/s], commands[i] = the rotor command APPLIED during the
                      physics step from times[i] to times[i + 1] (so with a delay, the
                      command that has arrived, not the one just computed)
        where n = round(t_end / dt_physics).
    """

    x = x0
    n = round(t_end / dt_physics)

    times = np.zeros(n+1)
    states = np.zeros((n+1, 16))
    commands = np.zeros((n, 4))
    computed = np.zeros((n, 4))
    states[0] = x0

    if wind is not None and wind.shape != (n,3):
        raise ValueError(f"wind matrix {wind.shape} does not have shape={n, 3}")

    ratio = dt_control/dt_physics
    rounded = round(dt_control/dt_physics)
    if abs(ratio - rounded) > 1e-8:
        raise ValueError(f"dt_control={dt_control} is not a whole number of dt_physics={dt_physics}")
    if rounded < 1:
        raise ValueError(f"dt_control={dt_control} must be atleast equal to dt_physics={dt_physics}")

    ratio_delay = delay/dt_physics
    rounded_delay = round(delay/dt_physics)

    # raise value error if delay is -ve or not whole number of phys steps
    if delay != 0.0 and (delay < 0.0 or abs(ratio_delay - rounded_delay) > 1e-8):
        raise ValueError("delay is negative or not a whole number of physics step")

    for i in range(n):
        t = i * dt_physics
        times[i+1] = (i+1) * dt_physics

        if i % rounded == 0:
            if sensor is not None:
                command = controller(t, sensor(x))
            else:
                command = controller(t, x)
        computed[i] = command

        if wind is not None:
            f = lambda t, s, u, p, wi=wind[i]: plant_derivative(t, s, u, p, wi)
        else:
            f = plant_derivative

        # edited to include delay, if delay 0 then rounded_delay is 0 and
        # loop works like without delay
        row = i - rounded_delay
        if row < 0:
            commands[i] = x0[12:16]
        else:
            commands[i] = computed[row]

        x_new = rk4_step(f, t, x, commands[i], dt_physics, params)
      
        states[i+1] = x_new
        x = x_new
        
    return times, states, commands