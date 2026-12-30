# Quadrotor Flight Dynamics and Control Simulator

A Python simulation of a 28 g quadrotor with Crazyflie 2.0 parameters. I used it to design a
cascaded PID controller and an LQR, then compared them on tests fixed before tuning began.

![Top view of both controllers flying a waypoint square and a figure-8](docs/figures/comparison.gif)

*Two of the evaluation runs seen from above, at twice real time. Everything here is simulated.
Nothing has flown on real hardware.*

[Findings](#findings) · [Results](#results) · [Delay study](#a-delay-prediction-that-failed) ·
[Model](#the-model) · [Controllers](#the-controllers) · [Run it](#run-it) ·
[Limitations](#limitations)

## Findings

- **The LQR met more of the limits on these tests.** It reached the target in all 300 Monte Carlo
  runs, against 217 for the PID, and a 2 m/s gust pushed it about half as far.
- **Both failed to track a moving setpoint within 0.10 m RMS.** Neither has feed-forward, so both
  lag. You can see it in the animation above.
- **The PID was better in places.** It overshot less on a step and stayed stable with about 1.4
  times as much delay between controller and motors.
- **One prediction was wrong.** The linear model said the LQR would go unstable at a 14.0 ms delay.
  It lasted to 24.5 ms, because I had analysed a slightly different loop from the one being flown.

## Results

Both controllers were frozen, then run once on five evaluation scenarios and 300 Monte Carlo
cases. The pass limits were written down before any tuning.

| Test | Measure | Limit | PID | LQR |
|---|---|---|---|---|
| E1 waypoint square | RMS error | 0.10 m | 0.474 m ✗ | 0.149 m ✗ |
| E2 figure-8 | RMS error | 0.10 m | 0.819 m ✗ | 0.468 m ✗ |
| E3a 2 m/s step gust | peak deviation | 0.20 m | 0.119 m ✓ | 0.057 m ✓ |
| E3b random gusts, 30 s | peak deviation | 0.20 m | 0.141 m ✓ | 0.074 m ✓ |
| E4 combined step | x settling time | 4 s | 4.97 s ✗ | 2.93 s ✓ |
| E4 combined step | x overshoot | 15 % | 0.44 % ✓ | 3.39 % ✓ |
| E5 Monte Carlo, 300 runs | success rate | 95 % | 72.3 % ✗ | 100 % ✓ |

These are the main measures. [results.md](results.md) has the rest, with every setting and seed.

![Tracking, gust response and Monte Carlo errors for both controllers](docs/figures/evaluation.png)

**Tracking.** The PID lags more because its position loop only sees the setpoint through the
integral term. I chose that structure to remove step overshoot, and this is its cost.

**Monte Carlo.** The PID's 83 failures are not instability. Its largest tilt in any run was 13.8°,
and every failure was a final position error between 0.10 and 0.21 m. Three failed runs replayed
without wind finished within 1.4 cm, so gusts at the moment of judging look like the cause.

<details>
<summary>Test conditions</summary>

- E1 to E4 are single runs with sensor noise and realistic motor limits.
- E5 also varies mass and inertia by ±20 %, the rotor coefficients by ±10 % and the motor time
  constant by ±30 %. Each run has its own random start and gusts, and both controllers get the
  same 300 cases.
- An E5 run succeeds if it ends within 0.1 m of the target, never tilts past 45° and stays above
  the ground.
- The 95 % confidence intervals on the success rate are 67.0 to 77.1 % for the PID and 98.7 to
  100 % for the LQR.

</details>

## A delay prediction that failed

After the evaluation I tested how much delay each controller could take between its output and the
motors. I fixed the linear model's predictions first, with a limit of ±20 %. Each run starts at
hover with a 1° kick.

![Angle remaining after a kick, against delay, for both controllers](docs/figures/delay.png)

| | Predicted | Simulated | Within 20 % |
|---|---|---|---|
| PID | 35.6 ms | 34.5 ms | ✓ |
| LQR | 14.0 ms | 24.5 ms | ✗ |

The LQR figure was for the wrong loop. It assumed measured rotor speeds, which would arrive late.
The LQR here estimates them from its own commands, and a delay to the motors doesn't affect that.
Two checks agree. Putting the estimate into the linear model gives 23.8 ms, and a simulated LQR
that reads the true rotor speeds fails at 13.5 ms.

Python and MATLAB had agreed on the original margin, because both analysed the same wrong loop.

## The model

A nonlinear rigid body with six degrees of freedom, driven by four rotors in an X layout:

```math
\begin{aligned}
m\dot{\mathbf v} &= T R\,\mathbf e_z - m g\,\mathbf e_z - R\,C\,R^{\mathsf T}(\mathbf v - \mathbf v_{\text{wind}}) \\
I\dot{\boldsymbol\omega} &= \boldsymbol\tau - \boldsymbol\omega \times I\boldsymbol\omega
\end{aligned}
```

Here $\mathbf v$ is the velocity, $R$ turns body axes into ground axes, $T$ is the total thrust and
$\mathbf e_z$ is a unit vector along z (up). $\boldsymbol\tau$ is the torque from the rotors,
$\boldsymbol\omega$ is the body rate and $C$ holds the linear drag coefficients.

| Part | How it is modelled |
|---|---|
| Attitude | ZYX Euler angles |
| Rotors | thrust and drag torque proportional to speed squared |
| Motors | first-order lag of 65 ms, speed limited to 3,052 rad/s |
| Wind | acts through the linear air drag |
| Sensors | white noise on every measurement the controllers use |
| Timing | fixed-step RK4 at 1 kHz, controller at 500 Hz with its output held between updates |

I checked the model before writing any controller:

| Check | Result |
|---|---|
| Free fall against the exact solution | within 10⁻¹³ m |
| Angular momentum in a torque-free spin | constant to 1 part in 10¹² |
| Halving the RK4 step | error falls by a factor of 16, as it should for fourth order |

The parameters come from Julian Förster's thesis, *System Identification of the Crazyflie 2.0
Nano Quadrocopter* (ETH Zurich, 2015,
[doi:10.3929/ethz-b-000214143](https://doi.org/10.3929/ethz-b-000214143)). Each value in
[config/vehicle.yaml](config/vehicle.yaml) has its page or equation, and the working where I
derived it from the published fits.

## The controllers

### Cascaded PID

Each loop sets the target for the faster loop inside it.

```mermaid
flowchart TD
    SP[Position and yaw setpoint] --> POS[Position loop, I-PD]
    SP -->|yaw| ATT
    SP --> ALT[Altitude loop, I-PD]
    POS -->|roll, pitch| ATT[Attitude loop, P]
    ATT -->|body rates| RATE[Rate loop, PD]
    RATE -->|torques| MIX[Inverse mixer]
    ALT -->|thrust| MIX
    MIX -->|rotor speeds| VEH[Motors and rigid body]
    VEH --> SENS[Sensor noise]
    SENS -.->|position, height, angles, rates| FB([Fed back to the four loops])
```

### LQR with integral action

![The LQR flying the waypoint square in 3D](docs/figures/e1_lqr.gif)

One 4 × 19 gain matrix maps the state error to the four rotor speeds. The 19 states are the 12
rigid-body states, the four rotor speeds and three position error integrals. Velocity and rotor
speed are estimated, because the controller only gets the same noisy measurements as the PID.

The rotor speeds matter. An LQR designed on the 12-state model, without motor lag, had a damping
ratio of only 0.05 once the lag was put back. Including the motors in the design raised it to
0.72.

<details>
<summary>Bode plots of both designs</summary>

![Bode plots of the loops at the plant input](docs/figures/bode.png)

The LQR curves are for the design model with measured rotor speeds, not the loop as flown.

</details>

### MATLAB cross-check

I repeated the LQR design in MATLAB's Control System Toolbox
([matlab/design_lqr.m](matlab/design_lqr.m)). The two gains agree to 1.7 × 10⁻¹¹ of the largest
entry, and the design-model margins match to three significant figures. That confirms the design
calculation but says nothing about the model, since both tools used the same matrices.

## Run it

Windows PowerShell, Python 3.12:

```powershell
git clone https://github.com/PremMagdum/crazyflie-quadrotor-sim.git
cd crazyflie-quadrotor-sim
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

| Command | What it does |
|---|---|
| `pytest` | runs the 677 tests in about 100 s |
| `python -m tools.run_scenario --list` | lists the scenarios |
| `python -m tools.run_scenario T5 --controller lqr` | flies a 1 m step, with plots and a GIF in `outputs/T5` |
| `python -m tools.delay_sweep kick` | repeats the delay study |

`T1` to `T5` are the tuning scenarios. The runner refuses the evaluation ones unless you pass
`--evaluation`, so they can't be tuned against by accident.

There is also a real-time mode for flying the simulated vehicle with a keyboard or gamepad. It is a
toy, and no result here comes from it:

```powershell
pip install -r requirements-interactive.txt
python -m tools.interactive
```

### Layout

| Folder | Contents |
|---|---|
| [quadsim/](quadsim) | dynamics, rotors, integrator, controllers, linearisation, metrics |
| [tools/](tools) | command-line runners, plots, Monte Carlo, MATLAB exchange |
| [config/](config) | vehicle parameters, gains and scenarios |
| [tests/](tests) | physics, controller and tool tests |
| [matlab/](matlab) | the LQR cross-check |

## Limitations

- Euler angles break down at ±90° pitch, so the model only suits flight near hover.
- Drag is frozen at its hover value and is small. A 2 m/s gust pushes with about 5 % of the
  vehicle's weight, so these gusts are mild.
- There is no ground contact. The simulated sensors have no bias or delay.
  Only a delay between controller and motors was tested.
- E1 to E4 use one random seed each. Only the Monte Carlo has a sample size.
- The margins come from a linear hover model that leaves out saturation.
- The PID's altitude derivative is unfiltered and passes position noise to the motors. This
  showed up after the controllers were frozen, so it is reported here and not fixed.

## Credit

I wrote the core code (dynamics, integrator, controllers and metrics), made the design choices and ran the
evaluation. AI assistance was used for nearly all the tests, the plotting and command-line tools, and
drafting this README.
