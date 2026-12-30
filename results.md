# Results

Every number in this project goes here with its scenario, settings, seed and date.
Anything run after a design decision is labelled **[post-decision]** and is not used to re-tune.

---

## Part A: Pre-registration (fixed in step 0, before any tuning)

> Status: **FROZEN** (decided 2026-12-13, at the end of step 0). Any later
> change is added in A5 as a dated amendment with its reason, never edited in place.

### A0. Common settings
- **Frame and units:** inertial frame z-up, SI units; angles in degrees here for readability only.
- **"Hover"** = at rest at position (0, 0, 1) m, level, yaw 0, motors at the hover speed.
- **Rates:** physics 1 kHz (RK4); controller 500 Hz with zero-order hold.
- **"All effects on"** = sensor noise (A0 noise below), motor lag (τ) and rotor-speed
  saturation. Parameter mismatch is tested in the Monte Carlo (E5), not in E1–E4, where the
  controller's model equals the plant.
- **Gust model:** wind enters through the linear drag term (drag uses velocity relative to the
  air). Step gust: constant wind switched on at a given time. Random gust: independent
  first-order low-pass filtered white noise on wind x and y, steady-state σ = 1 m/s, filter
  time constant 1 s, seeded.
  Known limit: drag is small (2 m/s of wind ≈ 0.014 N ≈ 5 % of weight), so gusts are mild.
- **Sensor noise:** IMU noise levels are taken from the MPU-9250 datasheet (the Crazyflie
  2.0's IMU) and cited. Position/velocity measurements are assumed to come from an external
  system, with a noise level taken from a cited source. Both are recorded as an amendment in
  A5 **before any step-5 tuning and before any evaluation run.** Step-4 tuning uses perfect
  sensing, so this does not leak into tuning.
- **Seeds:** tuning runs use seeds 1–99. Evaluation seeds are listed below and never used
  for tuning.

### A1. Tuning suite (tune against these freely)
Step applied at t = 0; all other setpoints held at hover. For attitude steps (T1–T3) the
position loops are off and the command goes straight to the attitude loop.

| ID | Scenario | Initial state | Command | Duration | Disturbances |
|----|----------|---------------|---------|----------|--------------|
| T1 | Roll step | hover | roll 0 → 10° | 5 s | step 4: none. Step 5 onward: all effects on |
| T2 | Pitch step | hover | pitch 0 → 10° | 5 s | as T1 |
| T3 | Yaw step | hover | yaw 0 → 30° | 5 s | as T1 |
| T4 | Altitude step | hover | z 1 → 2 m | 5 s | as T1 |
| T5 | Position step | hover | x 0 → 1 m | 5 s | as T1 |

### A2. Evaluation suite (never tuned against)
All with **all effects on** (A0). Run once per controller with settings frozen.

| ID | Scenario | Initial state | Command | Duration | Disturbances | Seeds |
|----|----------|---------------|---------|----------|--------------|-------|
| E1 | Waypoint square | hover | after 2 s, setpoint moves at 0.5 m/s along straight lines (0,0,1) → (1,0,1) → (1,1,1) → (0,1,1) → (0,0,1), holding 2 s at each corner | 18 s | all effects on | 501 |
| E2 | Figure-8 | hover | x = 1·sin(2πt/10) m, y = 0.5·sin(4πt/10) m, z = 1 m (2 m × 1 m, period 10 s), 2 laps from t = 0 | 20 s | all effects on | 502 |
| E3a | Step gust | hover | hold hover | 10 s | all effects on + wind 2 m/s in +x from t = 2 s to the end | 503 |
| E3b | Random gusts | hover | hold hover | 30 s | all effects on + random gusts (A0) | 504 |
| E4 | Combined manoeuvre | hover | at t = 1 s, step to (1, 0, 2) m and yaw 45°, all at once | 8 s | all effects on | 505 |
| E5 | Monte Carlo | see A4 | see A4 | 10 s | see A4 | 1000–1299 |

### A3. Pass criteria
Step metrics: rise time 10–90 %, 2 % settling time, overshoot as % of step size,
steady-state error = mean |error| over the last 1 s. Tracking error = Euclidean 3D position
error against the reference. A controller passes a scenario only if it meets every row that
applies.

| Metric | Applies to | Pass if |
|--------|------------|---------|
| Attitude step: 2 % settling time | T1–T3 (tuning targets) | ≤ 1.0 s |
| Attitude step: overshoot | T1–T3 (tuning targets) | ≤ 15 % |
| Altitude step: settling / overshoot / steady-state error | T4 (tuning target) | ≤ 3 s / ≤ 10 % / ≤ 2 cm |
| Position step: settling / overshoot / steady-state error | T5 (tuning target), E4 (each of x, z; yaw uses the attitude rows) | ≤ 4 s / ≤ 15 % / ≤ 2 cm |
| Trajectory: RMS / max tracking error | E1, E2 (whole run) | ≤ 0.10 m / ≤ 0.25 m |
| Gust: peak position deviation | E3a, E3b | ≤ 0.2 m |
| Gust: recovery time to within 5 cm (from gust onset) | E3a | ≤ 3 s |
| Time any motor is saturated | E1–E4 | ≤ 5 % of run |
| Monte Carlo success rate | E5 | ≥ 95 % (point estimate) |

### A4. Monte Carlo
- **Number of runs:** 300 per controller.
- **Seeds:** run i (i = 0…299) uses seed 1000 + i; each seed fixes all of that run's random
  draws (parameters, initial state, gusts, sensor noise). The same 300 seeds are used for both
  controllers.
- **Scenario:** start from hover plus a random initial offset; hold hover until t = 3 s, then
  the E4 command (step to (1, 0, 2) m and yaw 45°); run to t = 10 s. Random gusts (A0) and
  all effects on throughout.
- **What is randomised** (independent uniform draws; the plant changes, the controller keeps
  the nominal values):
  - initial position offset: ±0.5 m on each axis; initial roll, pitch, yaw: ±10° each
  - mass: ±20 %
  - inertia matrix: ±20 % (one factor per diagonal entry)
  - k_T: ±10 % (matches the ±10 % spread of k_T over the command range, `vehicle.yaml`)
  - k_Q: ±10 %
  - motor time constant τ: ±30 % (the least trusted fit: latency was not compensated)
- **"Success" definition:** at t = 10 s the position is within 0.1 m of (1, 0, 2) m; the tilt
  (angle of body z from vertical) never exceeds 45°; and z never falls below 0.
- **Uncertainty:** success rate reported with its 95 % Wilson score interval. If there are 0
  failures, also report the rule-of-three bound (failure rate < 3/300 = 1 % at 95 %).

### A5. Amendments

**Amendment 1 (2026-12-17): sensor noise model and levels.** Recorded before any step-5 tuning
and before any evaluation run, as A0 requires.

- **Model:** independent zero-mean Gaussian white noise added to each measured channel at every
  control step (500 Hz), drawn from a seeded generator. The controller gets the measured
  position, Euler angles and body rates. It does not use measured velocity (the PID
  differences position inside its D term) or rotor speeds.
- **Body rates p, q, r (gyro):** σ = 0.1 °/s = 1.745e-3 rad/s per axis. Source: MPU-9250 Product
  Specification Rev 1.0 (InvenSense, PS-MPU-9250A-01, 2014-01-17), Table 1, p. 8: gyroscope
  Total RMS Noise 0.1 °/s-rms at DLPFCFG = 2 (92 Hz).
- **Angles φ, θ, ψ:** σ = 0.008 rad (0.46°) per angle. Derived: the tilt error of an
  accelerometer-only estimate, σ_accel / g, with σ_accel = 8 mg-rms (same datasheet, Table 2,
  p. 9: accelerometer Total RMS Noise at DLPFCFG = 2 (94 Hz)). Conservative, since a real
  estimator also uses the gyro. Using the same value for yaw is an assumption.
- **Source check (2026-12-17):** both datasheet values were checked against the
  Rev 1.0 PDF. The Rev 1.1 file cited at first could not be downloaded (server error), so
  the citation now names Rev 1.0. Values unchanged.
- **Position x, y, z:** σ = 1 mm per axis. Source: Taffanel et al. 2021, "Lighthouse
  Positioning System: Dataset, Accuracy, and Precision for UAV Research" (arXiv 2104.11523):
  RMS jitter "in the sub-millimeter range" in most settings; 1 mm is the top of that range.
- **Not modelled (limitations):** gyro bias (datasheet zero-rate offset ±5 °/s, removed by
  start-up calibration on the Crazyflie); slow absolute position error of the external system
  (about 1–10 cm in the same sources); correlated or coloured noise.
- **Velocity for the LQR (decided 2026-12-20):** no measured-velocity channel is added.
  The LQR differences (and filters) the measured position, as the PID's D term does, so both
  controllers see the same sensors. (This settles the open item recorded here in step 5.)

---

**Amendment 2 (2026-12-20): LQR tuning scenarios.** Recorded before any LQR tuning run.
The LQR is tuned on T3, T4 and T5 only. T1 and
T2 are attitude-mode steps with the position loops off; a full-state LQR always regulates
position, so it cannot hold a steady 10° tilt (that tilt accelerates the vehicle sideways),
and T1/T2 are recorded as not applicable to the LQR. T3 is run with the LQR in position mode:
yaw step 0 → 30° while holding the hover position. The A3 rows for T3–T5 and every
evaluation scenario (E1–E5) are unchanged.

---

**Amendment 3 (2026-12-20): evaluation details that A3 and A4 leave open.** Recorded before
any evaluation run (no E1–E5 run has been made with either controller). No scenario, pass limit or seed
changes; this only fixes how each A3 row is measured.

1. **Freeze record.** The evaluated controllers are those with the file hashes in
   Part D0. Both controllers run in position mode on every evaluation scenario.
2. **No reference feed-forward.** Neither controller is given the setpoint's velocity (the
   LQR treats the setpoint as at rest; the PID's D term acts on the measured position). On the
   moving setpoints of E1 and E2 both are expected to lag; this is reported as a limitation of
   both, not fixed.
3. **Peak position deviation (E3a, E3b):** the largest 3D distance between the position and
   the hover setpoint (0, 0, 1) m. E3a: over the samples from gust onset (t ≥ 2 s). E3b: over
   the whole run.
4. **Recovery time (E3a):** the same convention as the settling time in `step_metrics`:
   measured from gust onset (t = 2 s) to the first sample after the last sample whose 3D
   deviation is above 0.05 m; 0 if no sample after onset is above 0.05 m; NaN (a fail) if
   the last sample is above 0.05 m.
5. **Tracking error (E1, E2):** the 3D position error against the reference at every physics
   sample (1 kHz) over the whole run, including E1's first 2 s hold. RMS and max over those
   samples.
6. **E4:** step metrics on the data from t = 1 s (the step time) onward: x and z each against
   the position row of A3 (≤ 4 s / ≤ 15 % / ≤ 2 cm), yaw against the attitude rows (≤ 1.0 s /
   ≤ 15 %).
7. **Saturation:** the percentage of control steps (500 Hz) at which any rotor command is at
   ω_min or ω_max, over the whole run; the definition already used in the step 4–6 reports.
8. **E5 details.**
   - The setpoint is (0, 0, 1) m, yaw 0, from t = 0 to 3 s, then the E4 command.
   - The vehicle starts at rest at the random offset (A4), with its rotors at the
     mismatched plant's own hover trim.
   - Every controller integrator (PID and LQI) starts at zero.
   - The random initial offset is drawn from its own stream of the run's seed, separate
     from the wind, noise and mismatch streams.
   - A run that diverges or hits a numerical error counts as a failure and is still logged.
9. **Margins (reported, not pass/fail).** The loop is broken at the plant input, in the
   virtual inputs [T, τx, τy, τz] (the mixer maps these one-to-one onto rotor speeds), one
   channel at a time with the others closed, on the continuous linear hover model.
   - LQR: L(s) = K (sI − A)⁻¹ B for each channel, from the saved design.
   - PID: roll, yaw and altitude loops, with each loop's L(s) built by hand from the
     controller and plant transfer functions. Pitch is taken as roll (Iyy is within 0.5 % of
     Ixx).

   Gain margin, phase margin and their crossover frequencies are reported, with the
   effect of the 500 Hz zero-order hold (about half a sample of delay) stated.

## Part B: Model verification (steps 1–3)

| Check | Setting | Tolerance | Result | Pass? | Date |
|-------|---------|-----------|--------|-------|------|
| Free fall | T = 0 from rest at z = 10 m, 1 s, RK4 dt = 1 ms; vs z₀ − ½gt², −gt | 1e-9 m, 1e-9 m/s | z err 3.2e-14 m, vz err 9.1e-14 m/s | ✓ | 2026-12-13 |
| Single-axis torque | τ = 1e-6 N m about x, y, z in turn, from rest, 1 s, dt = 1 ms; final angle vs ½(τ/I)t² | relative 1e-9 | 3.9e-15, 7.3e-15, 2.0e-16 | ✓ | 2026-12-13 |
| Torque-free rotation | ω₀ = (1, 0.5, 3) rad/s, level, 2 s, dt = 1 ms; drift of inertial angular momentum R·I·ω and kinetic energy | relative 1e-9 | L 1.0e-12, E 1.9e-16 | ✓ | 2026-12-13 |
| Intermediate-axis tumble | ω equation only (avoids gimbal lock), 10 rad/s about each body axis + 0.01 rad/s on the others, 25 s, dt = 1 ms | y flips (min rate < −9); x, z stay > 9 | y: flips, first sign change at 11.9 s, min −10.000 rad/s; x: min 9.9987; z: min 10.0000 | ✓ | 2026-12-13 |
| RK4 vs solve_ivp | 2 s manoeuvre (thrust 1.05 mg, torques (1, −0.8, 0.3)e-6 N m, moving and spinning start); RK4 dt = 1 ms vs DOP853 rtol = atol = 1e-13 | max abs diff 1e-9 (all 12 states) | 4.7e-13 | ✓ | 2026-12-13 |
| RK4 convergence order | same manoeuvre, dt = 20, 10, 5 ms vs the solve_ivp reference | error ratio per halving in (14, 18) (theory 16) | errors 2.57e-8, 1.59e-9, 9.91e-11; ratios 16.11, 16.06 | ✓ | 2026-12-13 |

Notes:
- The physics checks are in `tools/step1_checks.py` (run `python -m tools.step1_checks`) and asserted
  in `tests/test_physics_checks.py`. All runs are deterministic (no random numbers).
- Inertia used: diagonal only (`vehicle.yaml`, `derived.inertia_diagonal`).
- Tumble: since Iyy is only 0.5 % above Ixx, the instability is slow (flip after about 12 s at
  10 rad/s), and the spin passes through body x (not z) on the way over. The tumble cannot be run
  on the full Euler-angle state: a spin about body y drives θ through ±90° (gimbal lock).
- Mixer round-trip and open-loop hover with rotors are step 2 checks (below).

**Step 2: rotors, motors, mixer (16-state plant: rigid body + rotor speeds with first-order lag)**

| Check | Setting | Tolerance | Result | Pass? | Date |
|-------|---------|-----------|--------|-------|------|
| Hover trim | ω_trim = √(mg / 4k_T) | plant derivative = 0 within 1e-10 | 1900.86 rad/s per rotor; derivative 0 | ✓ | 2026-12-13 |
| Mixer round-trip | 50 random speed sets in [300, 3000] rad/s (seed 4): speeds → mixer → inverse mixer, and back | relative 1e-10 | passes | ✓ | 2026-12-13 |
| Saturation (inverse mixer) | 200 random demands incl. negative thrust and large torques (seed 5); 10 N thrust; T = 0.05 N with τ_z = 4e-4 N m | speeds always in [0, ω_max], never NaN | all in range; 10 N gives ω_max on all rotors; CCW rotors clipped to 0 and less yaw torque delivered | ✓ | 2026-12-13 |
| Motor lag step response | 1000 → 2000 rad/s command, RK4 dt = τ/100 | relative 1e-9 vs exact exponential | 63.2 % at τ, 95.0 % at 3τ | ✓ | 2026-12-13 |
| RK4 on 16-state plant vs solve_ivp | spin-up from 1800 rad/s, commands (1905, 1900, 1898, 1903) rad/s, 1 s, dt = 1 ms; DOP853 rtol = atol = 1e-12 | body 1e-9 abs; rotors 1e-11 rel | passes | ✓ | 2026-12-13 |
| Open-loop hover holds | start at trim, command trim, 5 s, dt = 1 ms | position and angle deviation < 1e-9 | 0.0 m, 0.0 rad | ✓ | 2026-12-13 |
| Open loop, 1° roll | trim rolled 1°, trim command, 5 s | y vs −½ g sin(1°) t², relative 1e-6 | y = −2.140101 m (formula −2.140101 m) | ✓ | 2026-12-13 |
| Open loop, rotor mismatch | rotor 1 commanded 1 rad/s (0.05 %) above trim, 3 s | must diverge: tilt > 10°, drift > 0.1 m | max tilt 39.0°, horizontal drift 5.931 m | ✓ | 2026-12-13 |
| Roll torque via mixer | hover thrust + τ_x = 1e-5 N m through the inverse mixer | ṗ = τ_x / I_xx, relative 1e-9 | ṗ = 0.603438 rad/s² (= τ_x / I_xx); ṗ = 0 at the instant of the command (rotors not yet at speed) | ✓ | 2026-12-13 |
| Saturation with lag | from hover, 10 N thrust demand, 1 s | rotor speed never above ω_max | max 3052.39978 rad/s (ω_max 3052.4) | ✓ | 2026-12-13 |

Notes:
- Step 2 checks: `tools/step2_checks.py` (run `python -m tools.step2_checks`), asserted in
  `tests/test_step2_checks.py`, `tests/test_rotors.py` and `tests/test_plant.py`. Deterministic.
- The open-loop drift is not exponential: with no restoring force, a torque integrates to rate,
  tilt, sideways acceleration, velocity and position (a chain of integrators), so a constant small
  error grows polynomially in time. Even 0.05 % on one rotor is enough to lose the vehicle within
  seconds, which is why every state needs feedback.

**Step 3: simulation loop (physics 1 kHz, controller 500 Hz, zero-order hold) and scenario runner**

| Check | Setting | Tolerance | Result | Pass? | Date |
|-------|---------|-----------|--------|-------|------|
| Controller timing | 1 s run, physics dt = 1 ms, controller dt = 2 ms; spy controller records each call | exactly 500 calls, at t = 0.002·k to 1e-12 s | 500 calls at the right times | ✓ | 2026-12-13 |
| Zero-order hold | 20 ms run; a different command at every control instant | each command applied for exactly 2 physics steps; controller sees the state at its call time | passes | ✓ | 2026-12-13 |
| Loop adds timing only | constant trim command, trim rolled 1°, 1 s; `simulate` vs step-2 open-loop RK4 | max abs diff 1e-12 (all 16 states) | passes | ✓ | 2026-12-13 |
| Bad control step rejected | dt_control = 1.5 ms with dt_physics = 1 ms | ValueError | raised | ✓ | 2026-12-13 |
| Runner: open-loop hover | `python -m tools.run_scenario check_hover`, 5 s | 12 rigid-body states constant to 1e-9 | final position (0, 0, 1.000000) m, attitude 0 | ✓ | 2026-12-13 |
| Runner: open loop, 1° roll | `check_tilt`, 5 s | y vs −½ g sin(1°) t², relative 1e-6 | y = −2.140101 m, same as step 2 | ✓ | 2026-12-13 |
| Runner: rotor mismatch | `check_mismatch`, rotor 1 at trim + 1 rad/s, 3 s | same as step 2 | max \|roll\| 39.05°, horizontal drift 5.931 m, same as step 2; tilt of body z from vertical reaches 49.4° | ✓ | 2026-12-13 |
| One-command gate | `python -m tools.run_scenario check_mismatch` | writes states, tracking and rotor plots, animation GIF and run data | all written | ✓ | 2026-12-13 |

Notes:
- Loop checks: `tests/test_sim.py` (9 tests). Runner and scenario checks: `tests/test_run_scenario.py`
  and `tests/test_scenarios.py`, which also check that `config/scenarios.yaml` matches the frozen
  tables in Part A (durations, steps, E1 corner timing, E2 formula, E4 step time, seeds, wind).
- Only the open-loop controller exists in step 3, so no tuning or evaluation scenario has been
  run with a controller. The runner refuses the evaluation suite without `--evaluation`.
- Deterministic (no random numbers in any step-3 run).
- **Correction to the step-2 "rotor mismatch" row (found 2026-12-13, step 3):** its "max tilt 39.0°"
  is the largest |roll| or |pitch| angle (`tools/step2_checks.py` takes max |φ|, |θ|), not the tilt
  of body z from vertical, which reaches 49.4° in the same run (cos tilt = cos φ cos θ). The number
  is right; only the label was. The row is left as logged.

## Part C: Tuning log (steps 4–6)

(each change: date, loop, gains before → after, scenario, metrics, reason)

### C1. Rate loop (step 4c)

**Working target** (set 2026-12-14). This is a
working target for tuning, not a pre-registered pass criterion: the rate loop has no row in A3.
It was set **after** some exploratory P-only runs on p (logged below), before any PD/PID
tuning. Reason for the speed: the attitude loop must reach 2 % settling ≤ 1.0 s (A3), and the
rate loop should be several times faster so the attitude loop can treat it as instant.

| Run | Axis | Step | Disturbance | Pass if |
|-----|------|------|-------------|---------|
| A (clean) | p, q | 0 → 2 rad/s | none | 2 % settling ≤ 0.25 s; overshoot ≤ 10 %; no rotor at a limit |
| A (clean) | r | 0 → 1 rad/s | none | 2 % settling ≤ 0.25 s; overshoot ≤ 10 %; no rotor at a limit |
| B (disturbed) | p, q | 0 → 2 rad/s | rotor 1 +1 % thrust from t = 0 | \|ss error\| ≤ 2 % of the step over the last 0.2 s; no rotor at a limit |
| B (disturbed) | r | 0 → 1 rad/s | rotor 1 +1 % thrust from t = 0 | \|ss error\| ≤ 2 % of the step over the last 0.2 s; no rotor at a limit |

- Every run: `tools/rate_step.py`, start at hover trim, thrust held at m g, 1.0 s, physics
  1 kHz RK4, controller 500 Hz ZOH, no noise. The same gains are used for runs A and B.
- Yaw step is smaller (1 rad/s) because yaw torque authority at hover is about 10× lower than
  roll (≈ 1.6 × 10⁻³ vs ≈ 8.9 × 10⁻³ N m, from the mixer at hover trim).
- Disturbance: rotor 1 (front-right) gives 1 % more thrust than commanded. At hover this is
  Δτ = [−2.23 × 10⁻⁵, −2.23 × 10⁻⁵, −4.10 × 10⁻⁶] N m (x, y, z), so it disturbs all three
  axes. The size was chosen as a test value, not taken from a measured rotor spread.

**Runs**

| Date | Axis | Gains (kₚ, kᵢ, k_d) | Step, disturbance | Rise 10–90 % | 2 % settling | Overshoot | ss error | At limit | Note |
|------|------|------|------|------|------|------|------|------|------|
| 2026-12-14 | p | 1.31e-4, 0, 0 | 0.5 and 3.0 rad/s, none | 0.191 s | 0.542 s | 4.85 % | ≈ 0 | 0 % | exploratory; pencil design value (ζ = 0.7) |
| 2026-12-14 | p | 1.8e-4, 0, 0 | 0.5 and 3.0 rad/s, none | 0.141 s | 0.458 s | 10.06 % | ≈ 0 | 0 % | exploratory; P-only pick. Overshoot matches ζ ≈ 0.60 (predicted 9.6 %) |
| 2026-12-14 | p | 1.8e-4, 0, 0 | 2 rad/s, rotor 1 +1 % (run B) | 0.156 s | not reached | 3.31 % | 0.122 rad/s (6.1 %) | 0 % | fails B: P-only leaves d/kₚ ≈ 0.124 rad/s, as predicted |

| 2026-12-14 | p | 4.5e-2, 1e-3, 4e-4 | 2 rad/s, none (A) | 0.018 s | 0.037 s | 0.03 % | 0.00065 rad/s (0.03 %) | 2.0 % | **fails A** (saturates). Implied ωₙ ≈ 205 rad/s, ζ ≈ 0.95 |
| 2026-12-14 | p | 4.5e-2, 1e-3, 4e-4 | 2 rad/s, rotor 1 +1 % (B) | 0.018 s | 0.037 s | 0.01 % | 0.00017 rad/s (0.01 %) | 2.0 % | **fails B** (saturates); ss error small because kₚ is large, not because of kᵢ |
| 2026-12-14 | q | 4.5e-2, 1e-3, 4e-4 | 2 rad/s, none (A) | 0.018 s | 0.037 s | 0.03 % | 0.00066 rad/s (0.03 %) | 2.0 % | **fails A** (saturates) |
| 2026-12-14 | q | 4.5e-2, 1e-3, 4e-4 | 2 rad/s, rotor 1 +1 % (B) | 0.018 s | 0.037 s | 0.01 % | 0.00017 rad/s (0.01 %) | 2.0 % | **fails B** (saturates) |
| 2026-12-14 | r | 6.8e-2, 1e-3, 1e-3 (p, q held at 4.5e-2, 1e-3, 4e-4) | 2 rad/s, none | 0.046 s | 0.075 s | 0.06 % | 0.00127 rad/s (0.06 %) | 8.0 % | step is 2× the r target step. Implied ωₙ ≈ 190 rad/s, ζ ≈ 1.4 |
| 2026-12-14 | r | same | 1 rad/s, none (A) | 0.038 s | 0.074 s | 0.05 % | 0.00047 rad/s (0.05 %) | 4.8 % | **fails A** (saturates) |
| 2026-12-14 | r | same | 1 rad/s, rotor 1 +1 % (B) | 0.038 s | 0.074 s | 0.04 % | 0.00041 rad/s (0.04 %) | 4.8 % | **fails B** (saturates) |

| 2026-12-14 | p | 8.747e-4, 0, 2.629e-5 | 2 rad/s, none (A) | 0.073 s | 0.204 s | 4.49 % | 0.00 % | 0 % | worked design (ζ = 0.7, ζωₙ = 20 rad/s, ωₙ = 28.57 rad/s), PD only: passes A |
| 2026-12-14 | p | 8.747e-4, 0, 2.629e-5 | 2 rad/s, rotor 1 +1 % (B) | 0.074 s | 0.182 s | 3.16 % | 1.27 % | 0 % | same, passes B (d/kₚ ≈ 0.026 rad/s without kᵢ) |
| 2026-12-14 | p | 8.747e-4, 4.998e-3, 2.629e-5 | 2 rad/s, none (A) | 0.057 s | 0.419 s | 29.27 % | 0.04 % | 0 % | kᵢ/kₚ = ωₙ/5: fails A (overshoot, settling) |
| 2026-12-14 | p | 8.747e-4, 2.499e-3, 2.629e-5 | 2 rad/s, none (A) | 0.062 s | 0.701 s | 17.99 % | 1.05 % | 0 % | kᵢ/kₚ = ωₙ/10: fails A; B ss 0.96 % |
| 2026-12-14 | p | 8.747e-4, 1.250e-3, 2.629e-5 | 2 rad/s, none (A) | 0.067 s | 0.935 s | 11.53 % | 2.12 % | 0 % | kᵢ/kₚ = ωₙ/20: fails A; B ss 1.74 % |
| 2026-12-14 | p | 8.747e-4, 6.248e-4, 2.629e-5 | 2 rad/s, none (A) | 0.069 s | 0.875 s | 8.08 % | 1.96 % | 0 % | kᵢ/kₚ = ωₙ/40: fails A (slow integral tail); B ss 1.26 % |
| 2026-12-14 | q | 8.791e-4, 0, 2.642e-5 | 2 rad/s, A / B | 0.073 s | 0.204 s / 0.182 s | 4.49 % / 3.16 % | 0.00 % / 1.27 % | 0 % | worked design with Iyy, PD only: passes A and B (same as p to the printed digits) |
| 2026-12-14 | r | 1.545e-3, 0, 4.642e-5 (p, q held at 8.747e-4, 4.998e-3, 2.629e-5) | 1 rad/s, none (A) | 0.072 s | 0.204 s | 4.68 % | 0.00 % | 0 % | worked design with Izz, PD only: passes A. kₚ × step = 1.54e-3 N m ≈ 94 % of yaw authority |
| 2026-12-14 | r | same | 1 rad/s, rotor 1 +1 % (B) | 0.072 s | 0.199 s | 4.40 % | 0.26 % | 0 % | passes B |
| 2026-12-14 | r | 1.545e-3, kᵢ/kₚ = ωₙ/5 … ωₙ/40, 4.642e-5 | 1 rad/s, A | 0.057–0.069 s | 0.41–0.91 s | 8.2–28.8 % | 0.04–2.04 % | 0 % | every kᵢ tried fails A, as on p |

| 2026-12-14 | p | 8.747e-4, 0, 2.629e-5 | 2 rad/s, A / B | 0.073 s / 0.074 s | 0.204 s / 0.182 s | 4.49 % / 3.16 % | 0.00 % / 1.27 % | 0 % | **final gains**, all axes PD: passes A and B |
| 2026-12-14 | q | 8.791e-4, 0, 2.642e-5 (p and r held at the p gains) | 2 rad/s, A / B | 0.073 s / 0.074 s | 0.204 s / 0.182 s | 4.49 % / 3.17 % | 0.00 % / 1.26 % | 0 % | **final gains**: passes A and B. `--hold` gives both held axes the same gains, so r used the p gains here |
| 2026-12-14 | r | 1.545e-3, 0, 4.642e-5 (p, q held at the p gains) | 1 rad/s, A / B | 0.072 s / 0.072 s | 0.203 s / 0.199 s | 4.68 % / 4.41 % | 0.00 % / 0.26 % | 0 % | **final gains**: passes A and B |

**Decision (2026-12-14): rate loop is PD, kᵢ = 0 for now.**

| Axis | kₚ [N m/(rad/s)] | kᵢ [N m/rad] | k_d [N m/(rad/s²)] |
|------|------|------|------|
| p | 8.747e-4 | 0 | 2.629e-5 |
| q | 8.791e-4 | 0 | 2.642e-5 |
| r | 1.545e-3 | 0 | 4.642e-5 |

- Designed from the closed-loop equation I τₘ s² + (I + k_d) s + kₚ = 0 (derivative on
  measurement) with ζ = 0.7 and ζωₙ = 20 rad/s (ωₙ = 28.57 rad/s) on each axis's own inertia.
- Why kᵢ = 0: PD meets every row of the working target, including the 1 % rotor-mismatch
  run (error d/kₚ ≈ 1.3 % of the step on p, q). Every kᵢ tried (kᵢ/kₚ = ωₙ/5 to ωₙ/40) failed
  run A, through overshoot (up to 29 %) or a slow integral tail (settling up to 0.94 s).
  Revisit in step 5, when real disturbances arrive.
- Margin to watch: on r, kₚ × 1 rad/s = 1.55e-3 N m, about 94 % of the yaw torque
  authority at hover (≈ 1.64e-3 N m). It does not saturate here, but there is little headroom
  once the full cascade also changes thrust.

How the 4.5e-2 / 6.8e-2 gains were found: they were raised by hand until the rate plot looked
good, without checking the saturation line. Next attempt: design from the equations first.

Units: kₚ [N m/(rad/s)], kᵢ [N m/rad], k_d [N m/(rad/s²)]. All runs above were rerun
with `tools/rate_step.py` (deterministic) to log exact numbers.

### C2. Attitude loop (step 4d)

**Target:** the pre-registered A3 rows for T1–T3: 2 % settling ≤ 1.0 s and overshoot ≤ 15 %,
steady-state error over the last 1 s. Run with `python -m tools.run_scenario T1 --controller pid`
(also T2, T3): the runner prints these metrics against the targets. Rate loop as decided in C1.
Thrust is held at m g (no altitude loop yet), so the vehicle drifts and sinks while tilted.

**Decision (2026-12-14): attitude loop is P only.** In `config/pid_gains.yaml`:

| Angle | kₚ [1/s] | kᵢ | k_d | rate_max [rad/s] |
|------|------|------|------|------|
| φ | 5.0 | 0 | 0 | 2.0 |
| θ | 5.0 | 0 | 0 | 2.0 |
| ψ | 6.0 | 0 | 0 | 1.0 |

- Design: with the closed rate loop (ωₙ = 28.57 rad/s, ζ = 0.7) the attitude loop sees
  k ωₙ² / (s (s² + 2ζωₙ s + ωₙ²)). 4/k ≤ 1.0 s needs k ≥ 4; separation of about 5× from the
  rate loop needs k ≤ 5.7. k = 5: phase margin 75.8°, slowest pole −6.96 (faster than 4/k
  suggests). Yaw k = 6 because the 30° step is first clipped at the 1 rad/s rate limit, which
  made T3 settle in 0.800 s at k = 5; at k = 6 it is 0.707 s (phase margin 72.9°, separation 4.8×).
- kᵢ = k_d = 0: the attitude plant contains an integrator, so P gives zero steady-state error.
- rate_max = the range the rate-loop target was tested over (C1).
- Result (from the file, 2026-12-14): T1 and T2 settle in 0.614 s, T3 in 0.707 s, 0 % overshoot,
  0 % saturation: all three meet the A3 attitude rows.

**Runs**

| Date | Scenario | Gains (kₚ, kᵢ, k_d) per angle | rate_max [rad/s] | Rise 10–90 % | 2 % settling | Overshoot | ss error | At limit | Note |
|------|------|------|------|------|------|------|------|------|------|
| 2026-12-14 | T1, T2 | φ, θ: 5, 0, 0; ψ: 5, 0, 0 | 2, 2, 1 | 0.317 s | 0.614 s | 0.00 % | 0.0000° | 0 % | design run (P only). Linear model: dominant pole −6.96, phase margin 75.8° |
| 2026-12-14 | T3 | φ, θ: 5, 0, 0; ψ: 5, 0, 0 | 2, 2, 1 | 0.466 s | 0.800 s | 0.00 % | 0.0000° | 0 % | design run; yaw rate clipped at 1 rad/s at the start |
| 2026-12-14 | T1, T2 | φ, θ: 6, 0, 0; ψ: 6, 0, 0 | 2, 2, 1 | 0.235 s | 0.477 s | 0.00 % | 0.0000° | 0 % | design run. Linear model: dominant pole −9.18, phase margin 72.9° |
| 2026-12-14 | T3 | φ, θ: 6, 0, 0; ψ: 6, 0, 0 | 2, 2, 1 | 0.438 s | 0.707 s | 0.00 % | 0.0000° | 0 % | design run |
| 2026-12-14 | T1, T2 | φ, θ: 5, 0, 0; ψ: 6, 0, 0 | 2, 2, 1 | 0.317 s | 0.614 s | 0.00 % | 0.0000° | 0 % | adopted design |
| 2026-12-14 | T3 | φ, θ: 5, 0, 0; ψ: 6, 0, 0 | 2, 2, 1 | 0.438 s | 0.707 s | 0.00 % | 0.0000° | 0 % | adopted design |

### C3. Altitude loop (step 4e)

**Target:** the pre-registered A3 row for T4 (z 1 → 2 m from hover): 2 % settling ≤ 3 s,
overshoot ≤ 10 %, steady-state error ≤ 2 cm (mean |z − 2 m| over the last 1 s). Run with
`python -m tools.run_scenario T4 --controller pid`: the runner prints these against the targets.
Rate and attitude loops as decided in C1 and C2. Until step 4f only z is controlled; attitude is
held level, so x and y stay at 0 with perfect sensing.

**Decision (2026-12-15): altitude loop is PD, ζ = 0.8, ωₙ = 3 rad/s.** In
`config/pid_gains.yaml`: z = [kₚ, kᵢ, k_d] = [9.0, 0, 4.8], accel_max = 5.0 m/s².

- Design model: z̈ = a_z_des (motor lag ignored). With D on the measurement the closed loop is
  kₚ / (s² + k_d s + kₚ), no zero, so kₚ = ωₙ² and k_d = 2ζωₙ.
- The first design was ζ = 0.7, ωₙ = 3 (kₚ 9, k_d 4.2): passes, but 4.83 % overshoot makes it
  ring back into the 2 cm band (settling 1.810 s). A second was ζ = 0.8, ωₙ = 2.5 (6.25, 4.0):
  1.452 s, 0.83 %. ζ = 0.8, ωₙ = 3 keeps the first design's kₚ (steady-force error ∝ 1/kₚ, about 30 % less
  than kₚ = 6.25) with the second's damping: the fastest settling and lowest overshoot of the three.
- Cost: the highest k_d of the three, so the most sensor noise through the D term (judge in step
  5). Separation from the motor-lag pole (1/τ ≈ 15.5 rad/s) is about 5.2×.
- kᵢ = 0: the m g feedforward is exact with a perfect model. With mass mismatch (step 5) PD leaves
  an offset of about Δm g / (m kₚ) (5 % heavier: about 5.5 cm > 2 cm), so kᵢ may be needed then.
- accel_max = 5 m/s² (≈ g/2, symmetric): +5 needs 0.415 N (58.5 % of T_max, rotors at 77 % of
  ω_max), leaving rotor range for the attitude torques; −5 keeps T = 0.135 N (rotors at 70 % of
  hover speed), well clear of the T = 0 floor at −g, where the rotors can no longer make torque
  differences. In T4 the first demand is kₚ × 1 m = 9 m/s², clipped to 5 until t = 0.209 s.
- Result (from the file, 2026-12-15): T4 rise 0.737 s, settling 1.252 s, overshoot 0.61 %, ss
  error 0.000 cm, no rotor at a limit: meets the A3 altitude row.

**Runs**

| Date | Gains (kₚ, kᵢ, k_d) | accel_max [m/s²] | Rise 10–90 % | 2 % settling | Overshoot | ss error | At limit | Note |
|------|------|------|------|------|------|------|------|------|
| 2026-12-15 | 6.25, 0, 4.0 | none | 0.881 s | 1.436 s | 0.83 % | 0.003 cm | 0 % | second design: ζ = 0.8, ωₙ = 2.5 rad/s; passes all three |
| 2026-12-15 | 6.25, 0, 4.0 | 6.0 | 0.881 s | 1.437 s | 0.83 % | 0.003 cm | 0 % | limit barely touched |
| 2026-12-15 | 6.25, 0, 4.0 | 5.0 | 0.884 s | 1.452 s | 0.83 % | 0.003 cm | 0 % | **second design**, with limit; clipped for the first instants only |
| 2026-12-15 | 6.25, 0, 4.0 | 3.0 | 0.918 s | 1.547 s | 0.79 % | 0.003 cm | 0 % | tighter limit only slows the start |
| 2026-12-15 | 6.25, 0, 3.5 | none | 0.745 s | 2.151 s | 4.87 % | 0.010 cm | 0 % | ζ = 0.7 (sensitivity) |
| 2026-12-15 | 6.25, 0, 4.5 | none | 1.068 s | 1.926 s | 0.00 % | 0.002 cm | 0 % | ζ = 0.9 (sensitivity) |
| 2026-12-15 | 4.0, 0, 3.2 | none | 1.129 s | 1.814 s | 1.00 % | 0.014 cm | 0 % | ωₙ = 2.0 rad/s (sensitivity) |
| 2026-12-15 | 9.0, 0, 4.8 | none | 0.715 s | 1.184 s | 0.63 % | 0.000 cm | 0 % | ωₙ = 3.0 rad/s (sensitivity) |
| 2026-12-15 | 9.0, 0, 4.2 | 5.0 | 0.630 s | 1.810 s | 4.83 % | 0.002 cm | 0 % | **first design**: ζ = 0.7, ωₙ = 3 rad/s; passes all three |
| 2026-12-15 | 9.0, 0, 4.2 | none | 0.605 s | 1.746 s | 5.04 % | 0.002 cm | 0 % | first design's gains without the accel limit (comparison) |
| 2026-12-15 | 9.0, 0, 4.8 | 5.0 | 0.737 s | 1.252 s | 0.61 % | 0.000 cm | 0 % | adopted: ζ = 0.8, ωₙ = 3 rad/s; passes all three |

### C4. Position loop (step 4f)

**Target:** the pre-registered A3 row for T5 (x 0 → 1 m from hover): 2 % settling ≤ 4 s,
overshoot ≤ 15 %, steady-state error ≤ 2 cm (mean |x − 1 m| over the last 1 s). Run with
`python -m tools.run_scenario T5 --controller pid`: the runner prints these against the targets.
Rate, attitude and altitude loops as decided in C1–C3. Step 4 gate: the vehicle also flies the
position step cleanly (perfect sensing, no disturbances).

**Decision (2026-12-17): position loop is PD, ζ = 0.8, ωₙ = 1.4 rad/s.** In
`config/pid_gains.yaml`: x = y = [kₚ, kᵢ, k_d] = [1.96, 0, 2.24], accel_max = 3.0 m/s²,
tilt_max = 0.349 rad (20°).

- Design model: if the attitude loop were instant, ẍ ≈ g θ = a_x_des, the same double integrator
  as altitude, so kₚ = ωₙ² and k_d = 2ζωₙ. The attitude loop is not instant: its slowest
  closed-loop pole is at 6.96 rad/s (C2), so ωₙ ≤ 6.96 / 5 ≈ 1.4 rad/s for about 5× separation.
- ζ: the first design was ζ = 0.6, ωₙ = 1.2 (kₚ 1.44, k_d 1.44): it **failed** settling (4.299 s
  > 4 s), with 13.46 % overshoot against 9.5 % from the second-order formula (the extra comes
  from the attitude lag). A ζ sweep at ωₙ = 1.4 gave settling 4.890 / 3.458 / 3.039 / 2.414 /
  3.041 s for ζ = 0.6 / 0.7 / 0.75 / 0.8 / 0.85: U-shaped, because below 0.8 the overshoot is
  larger than the 2 % band and rings back, and above 0.8 the response creeps into the band.
  ζ = 0.8 has the most margin on both targets.
- tilt_max = 20°: (1) holding height at tilt t needs m g / cos t, impossible beyond t ≈ 67°
  (cos t = 1/2.58); (2) at 20° holding height takes 41 % of T_max, 62 % while also climbing at
  +5 m/s² (77 % at 40°), leaving rotor range for torques; (3) with tilt compensation the real
  sideways acceleration is g tan θ against the mapping's g θ: +4 % at 20°, +20 % at 40°.
- accel_max = 3 m/s²: 3/g = 0.31 rad (17.5°), so on one axis the acceleration limit acts before
  the tilt limit; tilt_max is a backstop when both axes ask at once (e.g. (3, 3) m/s² at 45°
  yaw needs 0.43 rad on one body axis).
- kᵢ = 0: with no wind nothing pushes sideways at the setpoint, so PD has no steady-state
  error. A steady wind needs a steady tilt, which PD only holds with an offset of a/kₚ; if
  step 5 models wind through the linear drag, 2 m/s gives about 0.5 m/s², an offset of about
  25 cm (> E3a's 0.2 m). So kᵢ is likely needed in step 5. Bound from Routh–Hurwitz on
  s³ + k_d s² + kₚ s + kᵢ: kᵢ < kₚ k_d = 4.39; a starting point kᵢ ≈ kₚ ωₙ / 5 ≈ 0.55 s⁻³.
- Result (from the file, 2026-12-17): T5 rise 1.382 s, settling 2.414 s, overshoot 0.04 %, ss
  error 0.029 cm, no rotor at a limit, y stays 0, height disturbed by 1.1 mm: meets the A3
  position row. Rerun on the full cascade: T4 1.252 s / 0.61 % / 0.000 cm (unchanged); T1–T3
  0.614 / 0.614 / 0.707 s, 0 % overshoot (unchanged).

**Runs**

| Date | Gains (kₚ, kᵢ, k_d) x = y | accel_max [m/s²] | tilt_max [rad] | Rise 10–90 % | 2 % settling | Overshoot | ss error | At limit | Note |
|------|------|------|------|------|------|------|------|------|------|
| 2026-12-17 | 1.44, 0, 1.44 | 3.0 | 0.698 (40°) | 1.247 s | 4.299 s | 13.46 % | 1.577 cm | 0 % | **first design**: ζ = 0.6, ωₙ = 1.2 rad/s (with accel_max 3); **fails settling** |
| 2026-12-17 | 1.44, 0, 1.44 | none | 0.698 (40°) | 1.247 s | 4.299 s | 13.46 % | 1.577 cm | 0 % | first design's gains, no accel limit: identical (limit never reached) |
| 2026-12-17 | 1.96, 0, 2.24 | 3.0 | 0.349 (20°) | 1.382 s | 2.414 s | 0.04 % | 0.029 cm | 0 % | **second design (adopted)**: ζ = 0.8, ωₙ = 1.4 rad/s; passes all three; max pitch 8.7° |
| 2026-12-17 | 1.96, 0, 2.24 | 3.0 | 0.698 (40°) | 1.382 s | 2.414 s | 0.04 % | 0.029 cm | 0 % | second design's gains, tilt_max 40°: identical (tilt limit never reached in T5) |
| 2026-12-17 | 1.96, 0, 1.96 | 3.0 | 0.349 (20°) | 1.165 s | 3.458 s | 5.83 % | 0.309 cm | 0 % | sensitivity: ζ = 0.7, ωₙ = 1.4 |
| 2026-12-17 | 1.96, 0, 1.68 | 3.0 | 0.349 (20°) | 1.031 s | 4.890 s | 14.87 % | 2.125 cm | 0 % | sensitivity: ζ = 0.6, ωₙ = 1.4; fails settling and ss error |
| 2026-12-17 | 1.44, 0, 1.92 | 3.0 | 0.349 (20°) | 1.693 s | 2.893 s | 0.38 % | 0.282 cm | 0 % | sensitivity: ζ = 0.8, ωₙ = 1.2 (first design's ωₙ, second's ζ); passes |
| 2026-12-17 | 3.24, 0, 2.88 | 3.0 | 0.349 (20°) | 0.963 s | 1.702 s | 0.01 % | 0.007 cm | 0 % | sensitivity: ζ = 0.8, ωₙ = 1.8 (separation 3.9×) |
| 2026-12-17 | 6.25, 0, 4.0 | 3.0 | 0.349 (20°) | 0.686 s | 2.455 s | 3.25 % | 0.074 cm | 0 % | sensitivity: ζ = 0.8, ωₙ = 2.5 (separation 2.8×): attitude lag shows as overshoot |
| 2026-12-17 | 1.96, 0, 2.38 | 3.0 | 0.349 (20°) | 1.548 s | 3.041 s | 0.00 % | 0.266 cm | 0 % | sensitivity: ζ = 0.85, ωₙ = 1.4; passes, slower creep into the band |
| 2026-12-17 | 1.96, 0, 2.1 | 3.0 | 0.349 (20°) | 1.258 s | 3.039 s | 2.37 % | 0.080 cm | 0 % | sensitivity: ζ = 0.75, ωₙ = 1.4; passes, overshoot rings back into the band |

### C5. Non-ideal effects (step 5)

**Pre-registration (2026-12-18), written before any step-5 gate or first-look run.** Grids are in
`tools/step5_sweep.py`; the rule is `quadsim.metrics.stability_check`.

1. **"Stable" (the gate rule).** Tilt = angle of body z from vertical, cos(tilt) = cos φ cos θ.
   "Last 1 s" = samples with t ≥ t_end − 1 s (the A3 steady-state window).
   - Position mode (T4, T5): tilt ≤ 45° at every sample; z ≥ 0 at every sample; over the last
     1 s, 3D position error ≤ 0.5 m and tilt ≤ 15°.
   - Attitude mode (T1–T3): tilt ≤ 45° at every sample; over the last 1 s, each of roll, pitch
     and yaw within 15° of its setpoint (yaw error wrapped). Position is not controlled in this
     mode (hover thrust only), so z and position error are reported but not used. *(With mass mismatch an attitude-mode run
     falls by design, which says nothing about the attitude loops.)*
   - This is a stability test, not a performance test: the A3 step metrics and rotor
     saturation are reported next to it but are not the gate.
2. **First look, one effect at a time** (everything else off; motor lag and saturation are
   always on), 42 runs:
   - baseline: T1–T5
   - sensor noise (Amendment 1): T1–T5, seeds 1, 2, 3
   - step gust (2 m/s along +x from t = 2 s, as E3a): T4, T5
   - random gusts (σ 1 m/s, τ 1 s, as E3b): T4, T5, seeds 1, 2, 3
   - mismatch corners: T4, T5, each of mass ×0.8 / ×1.2, inertia ×0.8 / ×1.2 (all three
     axes), k_T ×0.9 / ×1.1, τ ×1.3
3. **Gate:** T1–T5 with sensor noise + random gusts + random mismatch (A4 spreads), seeds
   1–10: 50 runs. **Passes if all 50 are stable.**
4. **kᵢ:** decided after the first look and before the gate run. Any retuning uses the tuning
   suite only and is logged here with the reason. The `effects: none` entries of T1–T5 in
   `config/scenarios.yaml` stay as they are; step-5 runs set the effects with the runner's
   overrides.

*Disclosure:* before this pre-registration two smoke runs were made while checking the runner
(not used for any decision): T4 with noise + step gust, seed 3 (x settled about 0.26 m
downwind, z about 4.5 cm low, A3 settling and ss error missed); T4 with mass ×1.2 (sag 21.8 cm,
as predicted from 0.2 g / kₚ).

**Baseline with drag (2026-12-18, perfect sensing, no wind, nominal plant).** The
step-4 numbers (C1–C4) were measured before step 5b added drag to the plant. With drag:

| Scenario | Rise 10–90 % | 2 % settling | Overshoot | ss error | Step 4 (no drag) settling / overshoot | A3 |
|---|---|---|---|---|---|---|
| T1 roll | 0.317 s | 0.614 s | 0 % | 0 | 0.614 s / 0 % | met |
| T2 pitch | 0.317 s | 0.614 s | 0 % | 0 | 0.614 s / 0 % | met |
| T3 yaw | 0.438 s | 0.707 s | 0 % | 0 | 0.707 s / 0 % | met |
| T4 z | 0.803 s | 1.419 s | 0.05 % | 0.00 cm | 1.252 s / 0.61 % | met |
| T5 x | 1.687 s | 3.300 s | 0 % | 0.41 cm | 2.414 s / 0.04 % | met |

Drag acts like extra velocity damping: c/m = 0.249 s⁻¹ (x) and 0.280 s⁻¹ (z) adds to k_d, so
ζ rises from 0.8 to about (2.24 + 0.249)/(2 × 1.4) ≈ 0.89 for x and (4.8 + 0.280)/(2 × 3) ≈ 0.85
for z: slower, with less overshoot. The attitude loops are unchanged (drag gives no torque).

**First look (2026-12-18, `python -m tools.step5_sweep first_look`).** Step-4 gains
(`config/pid_gains.yaml`, all kᵢ = 0).
One effect at a time; motor lag and saturation
always on. **42 of 42 runs stable.**

| Group | Scenario | Settings | Stable | Max tilt | Min z | Final pos err | Final ang err | Step metrics (settling / overshoot / ss error) | Sat |
|---|---|---|---|---|---|---|---|---|---|
| baseline | T1 | none | yes | 10.00° | -0.216 m | 13.732 m | 0.00° | roll: 0.614 s / 0.00 % / 0.000° ok | 0.0 % |
| baseline | T2 | none | yes | 10.00° | -0.216 m | 13.732 m | 0.00° | pitch: 0.614 s / 0.00 % / 0.000° ok | 0.0 % |
| baseline | T3 | none | yes | 0.00° | 0.900 m | 0.100 m | 0.00° | yaw: 0.707 s / 0.00 % / 0.000° ok | 0.0 % |
| baseline | T4 | none | yes | 0.00° | 1.000 m | 0.000 m | 0.00° | z: 1.419 s / 0.05 % / 0.00 cm ok | 0.0 % |
| baseline | T5 | none | yes | 8.74° | 0.999 m | 0.008 m | 0.07° | x: 3.300 s / 0.00 % / 0.41 cm ok | 0.0 % |
| noise | T1 | noise, seed 1 | yes | 10.08° | -0.288 m | 13.740 m | 0.08° | roll: 0.606 s / 0.77 % / 0.035° ok | 0.0 % |
| noise | T1 | noise, seed 2 | yes | 10.07° | -0.286 m | 13.731 m | 0.07° | roll: 0.602 s / 0.69 % / 0.045° ok | 0.0 % |
| noise | T1 | noise, seed 3 | yes | 10.09° | -0.280 m | 13.708 m | 0.09° | roll: 0.665 s / 0.87 % / 0.042° ok | 0.0 % |
| noise | T2 | noise, seed 1 | yes | 10.06° | -0.285 m | 13.721 m | 0.07° | pitch: 0.624 s / 0.59 % / 0.026° ok | 0.0 % |
| noise | T2 | noise, seed 2 | yes | 10.05° | -0.288 m | 13.742 m | 0.08° | pitch: 0.590 s / 0.52 % / 0.024° ok | 0.0 % |
| noise | T2 | noise, seed 3 | yes | 10.07° | -0.283 m | 13.728 m | 0.09° | pitch: 0.592 s / 0.65 % / 0.024° ok | 0.0 % |
| noise | T3 | noise, seed 1 | yes | 0.09° | 0.832 m | 0.168 m | 0.08° | yaw: 0.720 s / 0.38 % / 0.025° ok | 0.0 % |
| noise | T3 | noise, seed 2 | yes | 0.09° | 0.835 m | 0.166 m | 0.07° | yaw: 0.701 s / 0.37 % / 0.024° ok | 0.0 % |
| noise | T3 | noise, seed 3 | yes | 0.13° | 0.838 m | 0.163 m | 0.09° | yaw: 0.704 s / 0.29 % / 0.040° ok | 0.0 % |
| noise | T4 | noise, seed 1 | yes | 0.41° | 1.000 m | 0.044 m | 0.39° | z: nan s / 0.00 % / 3.71 cm miss | 0.0 % |
| noise | T4 | noise, seed 2 | yes | 0.45° | 1.000 m | 0.038 m | 0.24° | z: nan s / 0.00 % / 3.48 cm miss | 0.0 % |
| noise | T4 | noise, seed 3 | yes | 0.53° | 1.000 m | 0.046 m | 0.30° | z: nan s / 0.00 % / 4.12 cm miss | 0.0 % |
| noise | T5 | noise, seed 1 | yes | 7.71° | 0.956 m | 0.044 m | 0.39° | x: 3.573 s / 0.05 % / 0.32 cm ok | 0.0 % |
| noise | T5 | noise, seed 2 | yes | 8.14° | 0.961 m | 0.038 m | 0.29° | x: 2.908 s / 0.00 % / 0.26 cm ok | 0.0 % |
| noise | T5 | noise, seed 3 | yes | 7.77° | 0.955 m | 0.046 m | 0.30° | x: 3.121 s / 0.03 % / 0.20 cm ok | 0.0 % |
| step gust | T4 | wind step | yes | 3.60° | 1.000 m | 0.248 m | 3.22° | z: 1.419 s / 0.05 % / 0.04 cm ok | 0.0 % |
| step gust | T5 | wind step | yes | 8.74° | 0.999 m | 0.246 m | 3.29° | x: nan s / 24.65 % / 23.72 cm miss | 0.0 % |
| random gust | T4 | wind random, seed 1 | yes | 3.09° | 1.000 m | 0.197 m | 2.76° | z: 1.420 s / 0.04 % / 0.02 cm ok | 0.0 % |
| random gust | T4 | wind random, seed 2 | yes | 4.21° | 1.000 m | 0.240 m | 4.21° | z: 1.419 s / 0.04 % / 0.04 cm ok | 0.0 % |
| random gust | T4 | wind random, seed 3 | yes | 2.63° | 1.000 m | 0.119 m | 2.38° | z: 1.419 s / 0.05 % / 0.01 cm ok | 0.0 % |
| random gust | T5 | wind random, seed 1 | yes | 9.36° | 0.998 m | 0.199 m | 2.76° | x: 4.927 s / 0.00 % / 3.77 cm miss | 0.0 % |
| random gust | T5 | wind random, seed 2 | yes | 9.49° | 0.998 m | 0.242 m | 4.18° | x: nan s / 0.00 % / 20.04 cm miss | 0.0 % |
| random gust | T5 | wind random, seed 3 | yes | 8.35° | 0.999 m | 0.121 m | 2.37° | x: nan s / 0.00 % / 7.80 cm miss | 0.0 % |
| mismatch | T4 | mismatch mass=0.8 | yes | 0.00° | 1.000 m | 0.218 m | 0.00° | z: nan s / 21.80 % / 21.80 cm miss | 0.0 % |
| mismatch | T4 | mismatch mass=1.2 | yes | 0.00° | 1.000 m | 0.218 m | 0.00° | z: nan s / 0.00 % / 21.80 cm miss | 0.0 % |
| mismatch | T4 | mismatch inertia=0.8 | yes | 0.00° | 1.000 m | 0.000 m | 0.00° | z: 1.419 s / 0.05 % / 0.00 cm ok | 0.0 % |
| mismatch | T4 | mismatch inertia=1.2 | yes | 0.00° | 1.000 m | 0.000 m | 0.00° | z: 1.419 s / 0.05 % / 0.00 cm ok | 0.0 % |
| mismatch | T4 | mismatch k_thrust=0.9 | yes | 0.00° | 1.000 m | 0.121 m | 0.00° | z: nan s / 0.00 % / 12.11 cm miss | 0.0 % |
| mismatch | T4 | mismatch k_thrust=1.1 | yes | 0.00° | 1.000 m | 0.099 m | 0.00° | z: nan s / 9.91 % / 9.91 cm miss | 0.0 % |
| mismatch | T4 | mismatch motor_time_constant=1.3 | yes | 0.00° | 1.000 m | 0.000 m | 0.00° | z: 1.413 s / 0.00 % / 0.00 cm ok | 0.0 % |
| mismatch | T5 | mismatch mass=0.8 | yes | 8.61° | 1.000 m | 0.218 m | 0.08° | x: 3.489 s / 0.00 % / 0.57 cm ok | 0.0 % |
| mismatch | T5 | mismatch mass=1.2 | yes | 8.85° | 0.778 m | 0.218 m | 0.06° | x: 3.177 s / 0.00 % / 0.32 cm ok | 0.0 % |
| mismatch | T5 | mismatch inertia=0.8 | yes | 8.58° | 0.999 m | 0.008 m | 0.07° | x: 3.298 s / 0.00 % / 0.41 cm ok | 0.0 % |
| mismatch | T5 | mismatch inertia=1.2 | yes | 8.91° | 0.999 m | 0.008 m | 0.07° | x: 3.302 s / 0.00 % / 0.41 cm ok | 0.0 % |
| mismatch | T5 | mismatch k_thrust=0.9 | yes | 8.90° | 0.878 m | 0.121 m | 0.07° | x: 3.308 s / 0.00 % / 0.41 cm ok | 0.0 % |
| mismatch | T5 | mismatch k_thrust=1.1 | yes | 8.61° | 1.000 m | 0.099 m | 0.07° | x: 3.296 s / 0.00 % / 0.41 cm ok | 0.0 % |
| mismatch | T5 | mismatch motor_time_constant=1.3 | yes | 8.87° | 0.998 m | 0.008 m | 0.07° | x: 3.299 s / 0.00 % / 0.41 cm ok | 0.0 % |

What the first look shows (all with kᵢ = 0):
- **Steady offsets, as predicted by e = Δa / kₚ:** mass ×1.2 and ×0.8 give 21.80 cm (predicted
  0.2 g / 9 = 21.8 cm); k_T ×0.9 gives 12.11 cm (predicted g (1/0.9 − 1) / 9 = 12.1 cm) and
  ×1.1 gives 9.91 cm (g (1 − 1/1.1) / 9 = 9.9 cm); the step gust leaves T5 23.72 cm downwind
  (predicted 2 c_x / m / 1.96 = 25.4 cm; still converging over the last 1 s).
- **Inertia ±20 % and τ ×1.3:** no visible effect on T4/T5 (at most 0.006 s settling).
- **Noise:** the attitude loops barely notice (overshoot below 1 %, settling ±0.06 s), but T4
  sits 3.5–4.1 cm low. Extra run (T4, noise, seed 1, last 2 s): mean thrust command
  103.0 % of weight, mean thrust delivered 99.99 %. The altitude D term differences 1 mm
  position noise at 500 Hz (σ ≈ √2 × 0.001 / 0.002 ≈ 0.71 m/s, × k_d 4.8), so the thrust
  command has σ = 31 % of weight; the √ in the inverse mixer and the motor lag on ω turn that
  into a 3 % loss of mean thrust, held by an offset of about 0.03 g / kₚ ≈ 3.3 cm.
- **T3 height loss, 10 cm with no effects:** extra run (T3 baseline): during the yaw
  transient the delivered thrust dips to 97.6 % of weight at t = 0.05 s while the command stays
  at 100 %, because the motor lag acts on ω and thrust goes with ω². The vehicle picks up a
  sink rate of about 3.3 cm/s that only drag slows; attitude mode has no height control.
- **T1/T2 drift 13.7 m and go below z = 0** in attitude mode: holding 10° of tilt with hover
  thrust accelerates the vehicle sideways and loses lift. This is why the attitude-mode rule
  does not use z or position.
- No rotor reached a limit in any run.

**kᵢ, try 1 (2026-12-18): third pole at s = −p, p = 0.25 rad/s** (gains
computed from k_d = 2ζωₙ + p, kₚ = ωₙ² + 2ζωₙp, kᵢ = ωₙ²p, keeping
ζ = 0.8 and each loop's ωₙ). Altitude (ωₙ = 3): kₚ 10.2, kᵢ 2.25, k_d 5.05. Position x, y
(ωₙ = 1.4): kₚ 2.52, kᵢ 0.49, k_d 2.49. Rate and attitude loops unchanged. Run with a
scratch gains file (`config/pid_gains.yaml` unchanged). Tuning suite only.

| Case | Gains | Rise | 2 % settling | Overshoot | ss error (last 1 s) | Error at 5 s | Sat | Stable |
|---|---|---|---|---|---|---|---|---|
| T4 | PD (step 4) | 0.803 s | 1.419 s | 0.05 % | 0.00 cm | −0.00 cm | 0 % | yes |
| T4 | PID p = 0.25 | 0.677 s | nan | 7.27 % | 3.92 cm | +3.45 cm | 0 % | yes |
| T4, mass ×1.2 | PD | nan | nan | 0.00 % | 21.80 cm | −21.80 cm | 0 % | yes |
| T4, mass ×1.2 | PID p = 0.25 | 1.260 s | nan | 0.00 % | 5.22 cm | −4.59 cm | 0 % | yes |
| T4, noise, seed 1 | PD | 0.861 s | nan | 0.00 % | 3.71 cm | −4.35 cm | 0 % | yes |
| T4, noise, seed 1 | PID p = 0.25 | 0.717 s | 4.508 s | 5.58 % | 1.99 cm | +1.11 cm | 0 % | yes |
| T5 | PD | 1.687 s | 3.300 s | 0.00 % | 0.41 cm | −0.18 cm | 0 % | yes |
| T5 | PID p = 0.25 | 1.046 s | nan | 16.44 % | 14.32 cm | +12.95 cm | 0 % | yes |
| T5, step gust | PD | 1.650 s | nan | 24.65 % | 23.72 cm | +24.65 cm | 0 % | yes |
| T5, step gust | PID p = 0.25 | 1.046 s | nan | 33.68 % | 31.06 cm | +28.43 cm | 0 % | yes |
| T5, noise, seed 1 | PD | 1.635 s | 3.573 s | 0.05 % | 0.32 cm | +0.01 cm | 0 % | yes |
| T5, noise, seed 1 | PID p = 0.25 | 1.108 s | nan | 14.46 % | 13.22 cm | +12.09 cm | 0 % | yes |

Result: p = 0.25 removes most of the mass offset (21.8 → 4.6 cm by 5 s) but adds a slow
overshoot tail to every setpoint step, worst in T5 (16 %, still 13 cm off at 5 s). Cause:
P and I act on the error, so the reference reaches the output through
(kₚs + kᵢ)/(s³ + k_ds² + kₚs + kᵢ), whose zero at −kᵢ/kₚ (−0.19 position, −0.22 altitude) does
not cancel the pole at −p = −0.25. The slow mode's share of a unit step is
A = 2ζωₙp / (ωₙ² − 2ζωₙp + p²), decaying as e^(−pt): position A = 0.383, predicting
0.383 e^(−1.25) = 11.0 cm at 5 s (measured 12.95 cm); altitude A = 0.153, predicting 4.4 cm
(measured 3.45 cm; drag adds damping the formula leaves out). Not adopted.

Linear-model check (2026-12-18; position loop on an ideal double integrator, ζ = 0.8,
ωₙ = 1.4, third pole at −p, no drag or inner-loop lag; `scipy.signal.step`): with P and I on the
error, a 1 m step overshoots 18.6 / 25.2 / 29.6 / 30.3 / 29.9 % for p = 0.25 / 0.5 / 1.0 / 1.4 /
2.0, so no p meets the 15 % row. With P on the measurement and only I on the error (I-PD: the
reference enters through kᵢ alone), overshoot is −11.0 (still rising at 10 s) / −1.2 / 0.0 /
0.3 / 0.9 % and the error at 5 s is −38.5 / −14.9 / −1.8 / +0.2 / +0.8 cm. A constant
0.5 m/s² push (≈ the 2 m/s step gust through drag) gives the same disturbance response in both
forms: peak 17.6 / 13.8 / 9.8 / 8.0 / 6.2 cm, left at 5 s 10.0 / 4.0 / 0.6 / 0.1 / −0.1 cm.
Predictions only, to be checked on the nonlinear sim.

**kᵢ, try 2 (2026-12-18): I-PD, p = ωₙ** (gains:
altitude kₚ 23.4, kᵢ 27, k_d 7.8; position kₚ 5.096, kᵢ 2.744, k_d 3.64;
from a separate gains file, not kept). "Thrust σ / mean" = commanded
thrust over t ≥ 3 s, as a fraction of the weight.

| Case | Gains | Rise | 2 % settling | Overshoot | ss error | Error at 5 s | Thrust σ / mean | Stable |
|---|---|---|---|---|---|---|---|---|
| T4 | PD (step 4) | 0.803 s | 1.419 s | 0.05 % | 0.00 cm | −0.00 cm | 0.000 / 1.000 | yes |
| T4 | I-PD, start from setpoint | 0.494 s | 2.486 s | 14.86 % | 0.04 cm | −0.01 cm | 0.001 / 1.001 | yes |
| T4, mass ×1.2 | PD | nan | nan | 0.00 % | 21.80 cm | −21.80 cm | 0.000 / 1.200 | yes |
| T4, mass ×1.2 | I-PD, start from setpoint | 0.668 s | 2.378 s | 9.10 % | 0.01 cm | −0.00 cm | 0.001 / 1.200 | yes |
| T4, noise, seed 1 | PD | 0.861 s | nan | 0.00 % | 3.71 cm | −4.35 cm | 0.309 / 1.030 | yes |
| T4, noise, seed 1 | I-PD, start from setpoint | 0.511 s | 2.079 s | 19.18 % | 0.39 cm | −0.66 cm | 0.382 / 1.051 | yes |
| T5 | PD | 1.687 s | 3.300 s | 0.00 % | 0.41 cm | −0.18 cm | 0.000 / 1.000 | yes |
| T5 | I-PD, start from setpoint | 0.718 s | nan | 18.41 % | 4.62 cm | +2.48 cm | 0.000 / 1.000 | yes |
| T5, step gust | PD | 1.650 s | nan | 24.65 % | 23.72 cm | +24.65 cm | 0.000 / 1.002 | yes |
| T5, step gust | I-PD, start from setpoint | 0.718 s | nan | 24.49 % | 8.69 cm | +5.06 cm | 0.001 / 1.002 | yes |
| T5, noise, seed 1 | PD | 1.635 s | 3.573 s | 0.05 % | 0.32 cm | +0.01 cm | 0.309 / 1.030 | yes |
| T5, noise, seed 1 | I-PD, start from setpoint | 0.758 s | nan | 29.49 % | 5.06 cm | +2.80 cm | 0.382 / 1.051 | yes |

The integrator works (mass offset 21.80 → 0.00 cm; noise sag 3.71 → 0.39 cm, with the mean
thrust command now at 1.051 W to make up the loss), but the steps overshoot 15–29 % against
the linear prediction of 0.3 %. Cause (an error in the specification): the bumpless start set the
integral to kₚ·r/kᵢ on the first call, and T4/T5 step the setpoint AT t = 0, the first call.
That puts kₚ·r into the integral, so u = kₚ(r − y) + kᵢ∫e: the P-on-error form again, which the
linear model gave about 30 % overshoot for p = 1.4. Corrected rule: integral = kₚ·y/kᵢ (output
starts at zero whatever the setpoint). Check in a scratch copy with that one line changed (same gains):

| Case | Rise | 2 % settling | Overshoot | ss error | Error at 5 s | Stable |
|---|---|---|---|---|---|---|
| T4 | 1.102 s | 1.898 s | 0.61 % | 0.01 cm | −0.00 cm | yes |
| T4, mass ×1.2 | 1.064 s | 1.981 s | 0.24 % | 0.00 cm | −0.00 cm | yes |
| T4, noise, seed 1 | 1.525 s | 3.079 s | 0.00 % | 0.67 cm | −0.84 cm | yes |
| T5 | 2.339 s | 4.023 s | 0.72 % | 0.69 cm | +0.72 cm | yes |
| T5, step gust | 1.910 s | nan | 3.93 % | 3.75 cm | +3.30 cm | yes |
| T5, noise, seed 1 | 2.788 s | 4.671 s | 0.00 % | 3.13 cm | −1.67 cm | yes |

No rotor reached a limit in any run. Re-run after the fix was made in the code: all six
numbers identical.

**Position ωₙ sensitivity (2026-12-18, adjusting ωₙ for T5
settling).** I-PD, ζ = 0.8, p = ωₙ, altitude unchanged; scratch gains files. Separation =
slowest attitude-loop pole 6.96 rad/s ÷ ωₙ. All runs stable, no rotor at a limit.

| ωₙ | kₚ, kᵢ, k_d | Sep. | T5: settling / overshoot / ss | T5 noise s1: settling / ss | T5 step gust: ss / max tilt | T5 random gust s2: ss / max tilt |
|---|---|---|---|---|---|---|
| 1.4 | 5.096, 2.744, 3.640 | 4.97× | 4.023 s / 0.72 % / 0.69 cm | 4.671 s / 3.13 cm | 3.75 cm / 5.13° | 6.67 cm / 7.74° |
| 1.5 | 5.850, 3.375, 3.900 | 4.64× | 3.774 s / 0.84 % / 0.51 cm | 4.496 s / 2.43 cm | 3.26 cm / 5.32° | 5.51 cm / 8.65° |
| 1.6 | 6.656, 4.096, 4.160 | 4.35× | 3.554 s / 0.82 % / 0.56 cm | 4.354 s / 2.00 cm | 2.78 cm / 5.95° | 4.68 cm / 9.61° |
| 1.7 | 7.514, 4.913, 4.420 | 4.09× | 3.358 s / 0.78 % / 0.67 cm | 4.304 s / 1.91 cm | 2.33 cm / 6.83° | 4.04 cm / 10.63° |
| 1.8 | 8.424, 5.832, 4.680 | 3.87× | 3.179 s / 0.75 % / 0.69 cm | 4.180 s / 1.58 cm | 1.94 cm / 7.78° | 3.52 cm / 11.71° |

With noise no ωₙ in this range settles within 4 s: the 1 mm position noise keeps x moving in
and out of the 2 cm band. The step-gust and random-gust runs never settle because the gust
starts at t = 2 s, mid-step.

Chosen: ωₙ = 1.6 rad/s (meets the T5 settling and noise ss rows, keeps the separation above
4×), followed by a p sweep at ωₙ = 1.6 to see whether the margins can be increased.

**p sensitivity at ωₙ = 1.6 (2026-12-18).** I-PD, ζ = 0.8, altitude unchanged. Fastest
outer-loop pole = max(ωₙ, p); separation = 6.96 rad/s ÷ that. All runs stable, no rotor at a
limit.

| p | kₚ, kᵢ, k_d | Sep. | T5: settling / overshoot / ss | T5 noise s1: settling / ss | T5 step gust: ss / max tilt | T5 random gust s2: ss / max tilt |
|---|---|---|---|---|---|---|
| 0.8 | 4.608, 2.048, 3.360 | 4.35× | never / 0.00 % / 6.25 cm | never / 9.79 cm | 0.79 cm / 4.80° | 13.41 cm / 6.65° |
| 1.2 | 5.632, 3.072, 3.760 | 4.35× | 4.144 s / 0.04 % / 0.98 cm | never / 3.87 cm | 2.38 cm / 5.20° | 7.02 cm / 8.23° |
| 1.6 | 6.656, 4.096, 4.160 | 4.35× | 3.554 s / 0.82 % / 0.56 cm | 4.354 s / 2.00 cm | 2.78 cm / 5.95° | 4.68 cm / 9.61° |
| 2.0 | 7.680, 5.120, 4.560 | 3.48× | 3.241 s / 1.10 % / 1.01 cm | 4.204 s / 1.55 cm | 2.61 cm / 6.99° | 3.52 cm / 10.83° |
| 2.4 | 8.704, 6.144, 4.960 | 2.90× | 3.050 s / 1.27 % / 1.14 cm | 4.117 s / 1.32 cm | 2.33 cm / 7.94° | 2.78 cm / 11.94° |
| 3.2 | 10.752, 8.192, 5.760 | 2.18× | 2.845 s / 1.48 % / 1.10 cm | 4.114 s / 1.51 cm | 1.82 cm / 9.62° | 1.90 cm / 13.87° |

("never" = not inside the 2 % band by t = 5 s.) Small p is slow, as expected for I-PD: the
integral drives the step. Larger p widens the T5 margins but moves the third pole towards the
attitude loop, and raises k_d (noise: 0.71 m/s × k_d is 2.95 m/s² at p = 1.6 and 3.52 m/s² at
p = 2.4, against accel_max = 3 m/s²).

**Gate (2026-12-18, `python -m tools.step5_sweep gate`, final gains in
`config/pid_gains.yaml`: altitude I-PD ζ 0.8, ωₙ 3, p 3; position I-PD ζ 0.8, ωₙ 1.6, p 1.6;
rate and attitude unchanged).** T1–T5 × seeds 1–10, each with sensor noise (Amendment 1),
random gusts (σ 1 m/s, τ 1 s) and a random A4 parameter mismatch at once.
**50 of 50 runs stable: the step 5 gate passes.**

| Group | Scenario | Settings | Stable | Max tilt | Min z | Final pos err | Final ang err | Step metrics (settling / overshoot / ss error) | Sat |
|---|---|---|---|---|---|---|---|---|---|
| all effects | T1 | noise, wind random, mismatch random, seed 1 | yes | 10.08° | 1.000 m | 17.438 m | 0.08° | roll: 0.617 s / 0.75 % / 0.034° ok | 0.0 % |
| all effects | T1 | noise, wind random, mismatch random, seed 2 | yes | 10.07° | 1.000 m | 13.485 m | 0.07° | roll: 0.577 s / 0.69 % / 0.045° ok | 0.0 % |
| all effects | T1 | noise, wind random, mismatch random, seed 3 | yes | 10.08° | 1.000 m | 19.840 m | 0.09° | roll: 0.666 s / 0.85 % / 0.042° ok | 0.0 % |
| all effects | T1 | noise, wind random, mismatch random, seed 4 | yes | 10.05° | 1.000 m | 24.457 m | 0.07° | roll: 0.602 s / 0.50 % / 0.029° ok | 0.0 % |
| all effects | T1 | noise, wind random, mismatch random, seed 5 | yes | 10.06° | -9.324 m | 15.802 m | 0.08° | roll: 0.591 s / 0.57 % / 0.022° ok | 0.0 % |
| all effects | T1 | noise, wind random, mismatch random, seed 6 | yes | 10.10° | -11.235 m | 17.939 m | 0.10° | roll: 0.637 s / 1.00 % / 0.028° ok | 0.0 % |
| all effects | T1 | noise, wind random, mismatch random, seed 7 | yes | 10.13° | -2.139 m | 14.530 m | 0.11° | roll: 0.589 s / 1.31 % / 0.028° ok | 0.0 % |
| all effects | T1 | noise, wind random, mismatch random, seed 8 | yes | 10.11° | 1.000 m | 16.909 m | 0.11° | roll: 0.619 s / 1.10 % / 0.044° ok | 0.0 % |
| all effects | T1 | noise, wind random, mismatch random, seed 9 | yes | 10.11° | -15.076 m | 21.062 m | 0.11° | roll: 0.617 s / 1.08 % / 0.032° ok | 0.0 % |
| all effects | T1 | noise, wind random, mismatch random, seed 10 | yes | 10.08° | 1.000 m | 14.280 m | 0.08° | roll: 0.602 s / 0.77 % / 0.030° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 1 | yes | 10.06° | 1.000 m | 18.321 m | 0.07° | pitch: 0.622 s / 0.58 % / 0.026° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 2 | yes | 10.05° | 1.000 m | 12.377 m | 0.08° | pitch: 0.585 s / 0.52 % / 0.024° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 3 | yes | 10.06° | 1.000 m | 20.501 m | 0.09° | pitch: 0.577 s / 0.65 % / 0.023° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 4 | yes | 10.07° | 1.000 m | 25.054 m | 0.07° | pitch: 0.634 s / 0.67 % / 0.034° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 5 | yes | 10.10° | -9.338 m | 15.534 m | 0.09° | pitch: 0.596 s / 1.02 % / 0.040° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 6 | yes | 10.08° | -11.252 m | 17.128 m | 0.09° | pitch: 0.587 s / 0.78 % / 0.030° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 7 | yes | 10.06° | -2.155 m | 12.893 m | 0.11° | pitch: 0.606 s / 0.59 % / 0.031° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 8 | yes | 10.08° | 1.000 m | 17.511 m | 0.11° | pitch: 0.589 s / 0.79 % / 0.017° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 9 | yes | 10.10° | -15.075 m | 20.823 m | 0.11° | pitch: 0.616 s / 0.97 % / 0.033° ok | 0.0 % |
| all effects | T2 | noise, wind random, mismatch random, seed 10 | yes | 10.06° | 1.000 m | 17.579 m | 0.08° | pitch: 0.637 s / 0.61 % / 0.016° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 1 | yes | 0.09° | 1.000 m | 12.962 m | 0.08° | yaw: 0.711 s / 0.38 % / 0.024° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 2 | yes | 0.09° | 1.000 m | 5.085 m | 0.07° | yaw: 0.693 s / 0.37 % / 0.024° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 3 | yes | 0.13° | 1.000 m | 15.090 m | 0.09° | yaw: 0.685 s / 0.28 % / 0.041° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 4 | yes | 0.09° | 1.000 m | 20.349 m | 0.07° | yaw: 0.725 s / 0.24 % / 0.019° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 5 | yes | 0.10° | -8.290 m | 9.337 m | 0.09° | yaw: 0.692 s / 0.31 % / 0.034° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 6 | yes | 0.11° | -10.252 m | 11.305 m | 0.10° | yaw: 0.705 s / 0.24 % / 0.031° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 7 | yes | 0.13° | -1.015 m | 2.351 m | 0.11° | yaw: 0.696 s / 0.27 % / 0.044° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 8 | yes | 0.11° | 1.000 m | 10.344 m | 0.11° | yaw: 0.709 s / 0.24 % / 0.029° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 9 | yes | 0.11° | -14.107 m | 15.263 m | 0.11° | yaw: 0.717 s / 0.26 % / 0.044° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 10 | yes | 0.11° | 1.000 m | 8.120 m | 0.08° | yaw: 0.699 s / 0.29 % / 0.033° ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 1 | yes | 3.89° | 1.000 m | 0.056 m | 3.82° | z: 2.532 s / 0.54 % / 0.39 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 2 | yes | 5.41° | 1.000 m | 0.107 m | 5.41° | z: 2.791 s / 0.76 % / 0.37 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 3 | yes | 5.06° | 1.000 m | 0.116 m | 4.42° | z: 2.216 s / 0.36 % / 0.71 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 4 | yes | 3.10° | 1.000 m | 0.051 m | 2.26° | z: 2.701 s / 1.43 % / 0.82 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 5 | yes | 5.56° | 0.987 m | 0.124 m | 4.45° | z: 4.509 s / 0.00 % / 1.73 cm miss | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 6 | yes | 5.12° | 0.981 m | 0.147 m | 4.91° | z: 4.123 s / 0.00 % / 1.07 cm miss | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 7 | yes | 5.31° | 0.999 m | 0.078 m | 3.16° | z: 3.350 s / 0.27 % / 0.43 cm miss | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 8 | yes | 5.67° | 1.000 m | 0.078 m | 2.63° | z: 2.525 s / 0.31 % / 0.20 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 9 | yes | 3.51° | 0.962 m | 0.091 m | 3.50° | z: nan s / 0.00 % / 4.61 cm miss | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 10 | yes | 5.03° | 1.000 m | 0.107 m | 2.46° | z: 2.731 s / 0.70 % / 0.55 cm ok | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 1 | yes | 5.17° | 0.993 m | 0.068 m | 3.82° | x: 4.191 s / 1.04 % / 1.13 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 2 | yes | 6.66° | 0.989 m | 0.140 m | 5.25° | x: nan s / 0.00 % / 12.30 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 3 | yes | 4.99° | 0.990 m | 0.132 m | 4.33° | x: nan s / 0.00 % / 7.92 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 4 | yes | 4.96° | 1.000 m | 0.038 m | 2.42° | x: nan s / 0.00 % / 1.41 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 5 | yes | 5.47° | 0.892 m | 0.142 m | 4.34° | x: nan s / 0.00 % / 11.41 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 6 | yes | 5.28° | 0.862 m | 0.118 m | 5.09° | x: nan s / 11.59 % / 9.21 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 7 | yes | 7.50° | 0.951 m | 0.098 m | 3.07° | x: nan s / 0.00 % / 7.41 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 8 | yes | 6.09° | 0.996 m | 0.098 m | 2.64° | x: nan s / 4.53 % / 4.86 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 9 | yes | 3.74° | 0.814 m | 0.097 m | 3.49° | x: nan s / 0.00 % / 6.31 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 10 | yes | 4.88° | 0.992 m | 0.130 m | 2.44° | x: nan s / 0.00 % / 6.61 cm miss | 0.0 % |

Summary (reported next to the gate, not part of it):
- Attitude loops (T1–T3): every A3 row met in all 30 runs (settling 0.577–0.725 s, overshoot
  ≤ 1.31 %). T1–T3 drift sideways and, for heavy or weak plants (seeds 5, 6, 7, 9), fall below
  z = 0: attitude mode gives only the nominal hover thrust and does not control position.
- T4: A3 rows met in 6 of 10 runs; ss error 0.20–4.61 cm. Worst, seed 9 (mass ×1.150,
  k_T ×0.943: needs 22 % more thrust than the controller's model), still converging at 5 s.
- T5: A3 rows met in 0 of 10 runs; ss error 1.13–12.30 cm, max tilt ≤ 7.50°, lowest z 0.814 m
  (seed 9). With σ = 1 m/s random gusts the position wanders by several cm; the A3 rows were
  written for the undisturbed step.
- No rotor reached a limit in any of the 50 runs.

### C6. LQR design (step 6)

**Design model (2026-12-20).** The LQR is designed on the
16-state model (12 rigid-body states + 4 rotor speeds, input = rotor speed commands ω_cmd),
linearised about hover with `numerical_jacobian` on `plant_derivative`. The controller does
not measure rotor speeds: it estimates them by running the motor model
ω̇ = (ω_cmd − ω)/τ on its own commands (nominal τ). Velocity from differenced, filtered
position (A5).

**Why: design analysis (2026-12-20, throwaway script; linear models only, no
saturation, no noise; not a sim run).** Closed loop of the 12-state LQR gains on the
linearised 16-state plant (motor lag τ = 0.06466 s), with the state limits below:

| LQR designed on | Input limits | Worst damping ratio ζ, nominal τ | ζ at plant τ × 1.3 | Linear T5 2 % settling (16-state) |
|---|---|---|---|---|
| 12-state | δT 0.14 N, τx,y 5e-3, τz 1e-3 N m | 0.048 (λ = −3.67 ± 76.5j, 12.2 Hz, rotor-speed mode) | 0.028 | 1.73 s |
| 12-state | τx,y 1e-3 N m (rest as above) | 0.107 | 0.063 | 1.74 s |
| 12-state | τx,y 1e-4 N m | 0.278 | 0.206 | 1.82 s |
| 16-state | ω_cmd 300 / 600 / 1000 rad/s | 0.731 / 0.719 / 0.714 | 0.613 / 0.611 / 0.612 | 1.77 / 1.76 / 1.75 s |

The 12-state design puts the roll/pitch rate loop at about −377 rad/s, far above the motor
bandwidth 1/τ ≈ 15.5 rad/s, so with the lag it rings at about 12 Hz; making torque dearer
stops helping near ζ ≈ 0.28. Also found: loosening the p, q limits (2.0 and above) makes the
12-state design unstable on the 16-state plant (largest real part +0.52 at 2.0).

**Bryson starting point (2026-12-20, before any LQR tuning run).** Largest acceptable
deviation per state:

| States | Limit |
|---|---|
| x, y, z | 0.2, 0.2, 0.2 m |
| vx, vy, vz | 0.5, 0.5, 0.5 m/s |
| φ, θ, ψ | 0.25, 0.25, 0.3 rad |
| p, q, r | 0.8, 0.8, 1.8 rad/s |
| ω₁–ω₄ (rotor speeds) | weight 0 (not penalised) |
| ω_cmd deviation (input, each rotor) | 500 rad/s |

The earlier input limits in thrust/torque units (δT 0.14 N, τx,y 5e-3 N m, τz 1e-3 N m)
correspond at hover (ω₀ = 1900.86 rad/s) to rotor-speed deviations of 484, 532 and 580 rad/s.

In `config/lqr_weights.yaml`.

**Initial design (2026-12-20, `python -m tools.lqr_design`, weights above; linear 16-state
model, no saturation; design check, not a sim run).** K is 4 × 16. Rigid-body block of the
numerical A matches the analytic hover model to 1.64e-12. Closed-loop poles: slowest −2.625
(real); worst damping ratio 0.722 (−37.7 ± 36.1j and −37.8 ± 36.2j, about 5.8 Hz: the
rotor/rate modes); the others −2.886 ± 2.574j (×2, ζ 0.746), −3.071, −4.487,
−6.997 ± 3.256j (ζ 0.907), −12.746, −14.481, −2.625 (×2).

**Controllability of the 16-state model.** The Kalman rank test reports rank 4 of 16, but
the singular values of [B, AB, …, A¹⁵B] span 6.4e20, beyond double precision (about 16
digits): A¹⁵ reaches 6.9e17 (motor poles near −15.5) while the slow columns stay near 1e-2;
scaling the states by the Bryson limits does not fix it (span 1.3e19). The PBH test
(rank [λI − A, B] at each eigenvalue of A, throwaway script) gives 16 of 16 at every
eigenvalue, and the Riccati solve succeeds, so the model is controllable. The 12-state
model passes the Kalman test directly (rank 12, span 2.2e4).

**Controller settings (2026-12-20, chosen before any LQR run).** In
`config/lqr_weights.yaml` under `controller:`.
- `velocity_filter_tau` = 0.03 s. A simulation of 1 mm position noise differenced at
  500 Hz (throwaway script, seed 1, 2e5 samples): σ_v = 0.71 m/s raw; 0.095 / 0.049 / 0.020 /
  0.010 m/s with τ_f = 0.01 / 0.02 / 0.05 / 0.1 s. The lag (≈ τ_f) is well under the slowest
  closed-loop time constant (≈ 0.38 s).
- `position_error_max` = 0.3 m. With K above, the first rotor command from hover is 1,250 rad/s
  per metre of x or z error (above the 1,151 rad/s up-headroom for a 1 m step); 0.3 m gives
  375 rad/s.

**First LQR runs (2026-12-20, `python -m tools.run_scenario <T> --controller lqr
--no-animation [--effects all --seed 1]`, with the settings above).**
T3 is the yaw step with the position held (Amendment 2).

| Scenario | Effects | Rise 10–90 % | 2 % settling | Overshoot | ss error (last 1 s) | Rotor at a limit | A3 rows |
|---|---|---|---|---|---|---|---|
| T3 | none | 0.426 s | 0.733 s | 0.07 % | 0.0000° | 0.0 % | pass |
| T4 | none | 1.745 s | 2.787 s | 0.00 % | 0.047 cm | 0.0 % | pass |
| T5 | none | 2.162 s | 3.369 s | 0.00 % | 0.277 cm | 0.0 % | pass |
| T3 | noise, seed 1 | | 0.739 s | 0.30 % | 0.0099° | 0.0 % | pass |
| T4 | noise, seed 1 | | 2.790 s | 0.00 % | 0.049 cm | 0.0 % | pass |
| T5 | noise, seed 1 | | 3.368 s | 0.00 % | 0.310 cm | 0.0 % | pass |

T4 settles within 0.21 s of its 3 s target: the 0.3 m clip caps the approach speed.

**Mismatch corners, no integral action (2026-12-20, `--mismatch <corner>`, perfect
sensing).** Final height and A3 result:

| Scenario | Plant | Final z | ss error (A3 metric) | A3 rows |
|---|---|---|---|---|
| T4 (z 1 → 2 m) | mass ×1.2 | 1.753 m | 31.874 cm | settling and ss FAIL |
| T4 | mass ×0.8 | 2.226 m | 22.553 cm | settling and ss FAIL |
| T4 | k_T ×0.9 | 1.884 m | 11.781 cm | settling and ss FAIL |
| T5 (x 0 → 1 m) | mass ×1.2 | 0.796 m (x 0.9993 m) | 0.248 cm (x) | pass (x only) |
| T5 | mass ×0.8 | 1.226 m (x 0.9990 m) | 0.331 cm (x) | pass (x only) |
| T5 | k_T ×0.9 | 0.884 m (x 0.9992 m) | 0.280 cm (x) | pass (x only) |

The LQR has no integral action, so a thrust mismatch leaves a steady height offset (about
1.1–1.6 cm per % of mass). The PID removed the same offsets with kᵢ in step 5 (C5).

**Integral action (LQI), design analysis (2026-12-20, throwaway
scripts).** Integral states ζ = ∫(x, y, z error) dt, Bryson
limit L for each, the 16-state weights above unchanged.

Linear 19-state model (no clip, no saturation; mass ×1.2 as a constant −0.2g/1.2 on v̇z):

| L [m s] | Slowest pole | Worst ζ | mass ×1.2: peak sag, time to < 2 cm | 0.3 m z step: overshoot, 2 % settling |
|---|---|---|---|---|
| 0.05 | −2.248 | 0.639 | 6.0 cm, 1.21 s | 37.2 %, 1.84 s |
| 0.10 | −2.133 | 0.722 | 7.9 cm, 1.78 s | 30.3 %, 2.66 s |
| 0.20 | −1.110 | 0.722 | 10.1 cm, 2.83 s | 22.9 %, 4.03 s |
| 0.30 | −0.693 | 0.722 | 11.4 cm, 3.91 s | 18.7 %, 5.15 s |
| 0.50 | −0.405 | 0.722 | 12.9 cm, 6.08 s | 13.8 %, 6.91 s |
| 1.00 | −0.201 | 0.722 | 14.5 cm, 11.55 s | 8.6 %, 9.73 s |

Nonlinear plant, perfect sensing, 8 s runs, a reference LQI controller (clip 0.3 m, filter
0.03 s, no integration while a rotor is clipped), 1 m steps; overshoot / 2 % settling /
largest position error after t = 4 s (or final height error):

| L | Anti-windup | T4 | T4 mass ×1.2 | T4 mass ×0.8 | T5 | T5 mass ×1.2 |
|---|---|---|---|---|---|---|
| 0.1 | none (always integrate) | 22.7 %, 3.18 s | 19.5 %, 3.24 s | | 29.8 %, 3.74 s | 30.0 %, 3.73 s |
| 0.1 | band ±0.05 m | 0.7 %, 1.63 s | 0.0 %, never settles, 10.7 cm final | | 0.6 %, 1.95 s | 0.8 %, 1.94 s, 10.1 cm final z |
| 0.1 | band ±0.2 m | 3.1 %, 2.76 s, 0.2 cm | 0.1 %, 2.98 s, 0.1 cm | 11.1 %, 3.04 s, 0.1 cm | 3.1 %, 3.09 s, 0.6 cm | 3.2 %, 3.00 s, 0.6 cm |
| 0.1 | band ±0.3 m (= clip, so always) | 22.7 %, 3.18 s | 19.5 %, 3.24 s | 27.3 %, 3.17 s | 29.8 %, 3.74 s | 30.0 %, 3.73 s |
| 0.1 | setpoint prefilter τ 0.5 s | 12.9 %, 3.50 s | 12.7 %, 3.51 s | 14.7 %, 3.53 s | 22.3 %, 3.97 s | 22.2 %, 3.95 s |
| 0.2 | setpoint prefilter τ 0.5 s | 13.3 %, 4.81 s | 10.9 %, 4.79 s | 17.9 %, 4.94 s | 20.0 %, 5.38 s | 20.0 %, 5.36 s |

The band must be narrower than the clip (else it is always on) and wider than the offset the
integrator has to remove (≈ 10–14 cm at mass ×1.2 with these gains).

**LQI choices (2026-12-20, before any LQI run).** `integral_limits`
[0.1, 0.1, 0.1] m s and `integral_band` 0.2 m, in
`config/lqr_weights.yaml`. Design (`python -m tools.lqr_design`): 19 states, PBH controllable
(the Kalman matrix spans 2.7e23), slowest closed-loop pole −2.133 ± 1.099j, worst damping
0.722.

**LQI runs (2026-12-20, `python -m tools.run_scenario <T> --controller lqr
--no-animation [options]`, weights above).**

| Scenario | Options | Rise 10–90 % | 2 % settling | Overshoot | ss error (last 1 s) | Final z | Rotor at a limit | A3 rows |
|---|---|---|---|---|---|---|---|---|
| T3 | none | 0.426 s | 0.733 s | 0.06 % | 0.0000° | 1.000 m | 0.0 % | pass |
| T3 | `--effects all --seed 1` | 0.425 s | 0.739 s | 0.30 % | 0.0099° | 1.000 m | 0.0 % | pass |
| T4 | none | 1.059 s | 2.761 s | 3.07 % | 0.052 cm | 2.000 m | 0.0 % | pass |
| T4 | `--effects all --seed 1` | 1.060 s | 2.761 s | 3.08 % | 0.051 cm | 2.000 m | 0.0 % | pass |
| T5 | none | 1.307 s | 3.090 s | 3.09 % | 0.259 cm | 1.000 m | 0.0 % | pass |
| T5 | `--effects all --seed 1` | 1.308 s | 3.092 s | 3.11 % | 0.249 cm | 1.000 m | 0.0 % | pass |
| T4 | `--mismatch mass=1.2` | 1.821 s | 2.978 s | 0.06 % | 0.047 cm | 2.000 m | 0.0 % | pass |
| T4 | `--mismatch mass=0.8` | 0.741 s | 3.038 s | 11.06 % | 0.053 cm | 1.999 m | 0.0 % | settling and overshoot FAIL |
| T4 | `--mismatch k_thrust=0.9` | 1.382 s | 2.195 s | 0.43 % | 0.084 cm | 2.000 m | 0.0 % | pass |
| T5 | `--mismatch mass=1.2` | 1.290 s | 2.998 s | 3.21 % | 0.239 cm | 1.000 m | 0.0 % | pass |
| T5 | `--mismatch mass=0.8` | 1.334 s | 3.217 s | 2.96 % | 0.294 cm | 1.000 m | 0.0 % | pass |
| T5 | `--mismatch k_thrust=0.9` | 1.304 s | 3.093 s | 3.10 % | 0.259 cm | 1.000 m | 0.0 % | pass |

Integral action removes the height offsets found above (T4 mass ×1.2: 31.9 cm → 0.047 cm).
T4 with mass ×0.8 (a lighter plant, so too much thrust per command) overshoots 11.06 %.

**Step 6 gate: pre-registration (2026-12-20, written
before any first-look or gate run).** Grids in `tools/step5_sweep.py` (`--controller lqr`);
rule from `quadsim.metrics.stability_check` (the step 5 rule, C5), combined in
`tools/step5_sweep.lqr_stable`.

1. **"Stable".** Every LQR run is judged by the position-mode rule: tilt ≤ 45° and z ≥ 0 at
   every sample; over the last 1 s, 3D position error ≤ 0.5 m and tilt ≤ 15°. On T3 (yaw
   step, position held) the run must also have each of roll, pitch and yaw within 15° of its
   setpoint over the last 1 s (yaw error wrapped). A stability test, not a performance test:
   the A3 step metrics and rotor saturation are reported next to it.
2. **First look, one effect at a time** (everything else off; motor lag and saturation always
   on), 34 runs: baseline T3–T5; sensor noise T3–T5, seeds 1, 2, 3; step gust (as E3a) T4,
   T5; random gusts (as E3b) T4, T5, seeds 1, 2, 3; mismatch corners T4, T5, each of mass
   ×0.8 / ×1.2, inertia ×0.8 / ×1.2, k_T ×0.9 / ×1.1, τ ×1.3.
3. **Gate:** T3–T5 with sensor noise + random gusts + random mismatch (A4 spreads), seeds
   1–10: 30 runs. **Passes if all 30 are stable.**
4. Any retuning of Q, R or the controller settings uses the tuning suite only, is logged here
   with the reason, and happens before the gate run.

Commands: `python -m tools.step5_sweep first_look --controller lqr` and
`python -m tools.step5_sweep gate --controller lqr`.

**First look (2026-12-20, `python -m tools.step5_sweep first_look --controller lqr`,
weights `config/lqr_weights.yaml` as above).** One row (T5, random gusts, seed 3) was re-run
and gave the same numbers.

**34 of 34 runs stable.**

| Group | Scenario | Settings | Stable | Max tilt | Min z | Final pos err | Final ang err | Step metrics (settling / overshoot / ss error) | Sat |
|---|---|---|---|---|---|---|---|---|---|
| baseline | T3 | none | yes | 0.00° | 1.000 m | 0.000 m | 0.00° | yaw: 0.733 s / 0.06 % / 0.000° ok | 0.0 % |
| baseline | T4 | none | yes | 0.00° | 1.000 m | 0.002 m | 0.00° | z: 2.761 s / 3.07 % / 0.05 cm ok | 0.0 % |
| baseline | T5 | none | yes | 11.83° | 0.994 m | 0.006 m | 0.07° | x: 3.090 s / 3.09 % / 0.26 cm ok | 0.0 % |
| noise | T3 | noise, seed 1 | yes | 0.45° | 1.000 m | 0.001 m | 0.14° | yaw: 0.739 s / 0.30 % / 0.010° ok | 0.0 % |
| noise | T3 | noise, seed 2 | yes | 0.33° | 0.999 m | 0.001 m | 0.14° | yaw: 0.731 s / 0.23 % / 0.012° ok | 0.0 % |
| noise | T3 | noise, seed 3 | yes | 0.30° | 0.999 m | 0.001 m | 0.17° | yaw: 0.726 s / 0.20 % / 0.033° ok | 0.0 % |
| noise | T4 | noise, seed 1 | yes | 0.45° | 1.000 m | 0.002 m | 0.15° | z: 2.761 s / 3.08 % / 0.05 cm ok | 0.0 % |
| noise | T4 | noise, seed 2 | yes | 0.33° | 1.000 m | 0.002 m | 0.17° | z: 2.766 s / 3.07 % / 0.05 cm ok | 0.0 % |
| noise | T4 | noise, seed 3 | yes | 0.29° | 1.000 m | 0.002 m | 0.15° | z: 2.763 s / 3.05 % / 0.06 cm ok | 0.0 % |
| noise | T5 | noise, seed 1 | yes | 11.90° | 0.993 m | 0.006 m | 0.16° | x: 3.092 s / 3.11 % / 0.25 cm ok | 0.0 % |
| noise | T5 | noise, seed 2 | yes | 11.84° | 0.994 m | 0.007 m | 0.17° | x: 3.082 s / 3.06 % / 0.29 cm ok | 0.0 % |
| noise | T5 | noise, seed 3 | yes | 11.84° | 0.994 m | 0.006 m | 0.15° | x: 3.114 s / 3.06 % / 0.21 cm ok | 0.0 % |
| step gust | T4 | wind step | yes | 4.70° | 1.000 m | 0.012 m | 2.86° | z: 2.716 s / 3.07 % / 0.07 cm ok | 0.0 % |
| step gust | T5 | wind step | yes | 11.83° | 0.994 m | 0.018 m | 2.84° | x: 3.937 s / 8.17 % / 0.76 cm ok | 0.0 % |
| random gust | T4 | wind random, seed 1 | yes | 4.16° | 1.000 m | 0.017 m | 2.29° | z: 2.759 s / 3.04 % / 0.08 cm ok | 0.0 % |
| random gust | T4 | wind random, seed 2 | yes | 5.44° | 1.000 m | 0.050 m | 5.31° | z: 2.742 s / 3.03 % / 0.12 cm ok | 0.0 % |
| random gust | T4 | wind random, seed 3 | yes | 4.32° | 1.000 m | 0.048 m | 3.57° | z: 2.755 s / 3.06 % / 0.07 cm ok | 0.0 % |
| random gust | T5 | wind random, seed 1 | yes | 12.33° | 0.993 m | 0.021 m | 2.28° | x: 2.626 s / 2.23 % / 1.12 cm ok | 0.0 % |
| random gust | T5 | wind random, seed 2 | yes | 12.35° | 0.992 m | 0.048 m | 5.36° | x: 4.886 s / 2.92 % / 3.51 cm miss | 0.0 % |
| random gust | T5 | wind random, seed 3 | yes | 11.49° | 0.995 m | 0.047 m | 3.61° | x: nan s / 3.45 % / 1.89 cm miss | 0.0 % |
| mismatch | T4 | mismatch mass=0.8 | yes | 0.00° | 1.000 m | 0.001 m | 0.00° | z: 3.038 s / 11.06 % / 0.05 cm miss | 0.0 % |
| mismatch | T4 | mismatch mass=1.2 | yes | 0.00° | 1.000 m | 0.001 m | 0.00° | z: 2.978 s / 0.06 % / 0.05 cm ok | 0.0 % |
| mismatch | T4 | mismatch inertia=0.8 | yes | 0.00° | 1.000 m | 0.002 m | 0.00° | z: 2.761 s / 3.07 % / 0.05 cm ok | 0.0 % |
| mismatch | T4 | mismatch inertia=1.2 | yes | 0.00° | 1.000 m | 0.002 m | 0.00° | z: 2.761 s / 3.07 % / 0.05 cm ok | 0.0 % |
| mismatch | T4 | mismatch k_thrust=0.9 | yes | 0.00° | 1.000 m | 0.002 m | 0.00° | z: 2.195 s / 0.43 % / 0.08 cm ok | 0.0 % |
| mismatch | T4 | mismatch k_thrust=1.1 | yes | 0.00° | 1.000 m | 0.002 m | 0.00° | z: 2.943 s / 6.45 % / 0.04 cm ok | 0.0 % |
| mismatch | T4 | mismatch motor_time_constant=1.3 | yes | 0.00° | 1.000 m | 0.002 m | 0.00° | z: 2.745 s / 2.86 % / 0.06 cm ok | 0.0 % |
| mismatch | T5 | mismatch mass=0.8 | yes | 11.72° | 1.000 m | 0.007 m | 0.07° | x: 3.217 s / 2.96 % / 0.29 cm ok | 0.0 % |
| mismatch | T5 | mismatch mass=1.2 | yes | 11.93° | 0.906 m | 0.006 m | 0.06° | x: 2.998 s / 3.21 % / 0.24 cm ok | 0.0 % |
| mismatch | T5 | mismatch inertia=0.8 | yes | 11.54° | 0.994 m | 0.006 m | 0.06° | x: 3.076 s / 3.13 % / 0.26 cm ok | 0.0 % |
| mismatch | T5 | mismatch inertia=1.2 | yes | 12.14° | 0.994 m | 0.006 m | 0.07° | x: 3.105 s / 3.03 % / 0.26 cm ok | 0.0 % |
| mismatch | T5 | mismatch k_thrust=0.9 | yes | 12.05° | 0.945 m | 0.006 m | 0.07° | x: 3.093 s / 3.10 % / 0.26 cm ok | 0.0 % |
| mismatch | T5 | mismatch k_thrust=1.1 | yes | 11.64° | 1.000 m | 0.006 m | 0.07° | x: 3.092 s / 3.09 % / 0.26 cm ok | 0.0 % |
| mismatch | T5 | mismatch motor_time_constant=1.3 | yes | 12.24° | 0.993 m | 0.006 m | 0.07° | x: 3.094 s / 3.08 % / 0.26 cm ok | 0.0 % |

Notes (reported next to the first look, not part of it):
- A3 misses: T4 mass ×0.8 (11.06 % overshoot, 3.038 s; seen before), and T5 under random gusts
  seeds 2 and 3 (ss error 3.51 / 1.89 cm, x still moving with the gust at 5 s). The A3 rows
  were written for the undisturbed step; the PID's gust runs were read the same way in C5.
- Final angle errors of 2.3–5.4° in the gust runs are the steady tilt that holds position
  against the wind (drag), not an attitude error.
- T5 mass ×1.2 dips to z = 0.906 m (9.4 cm) and k_T ×0.9 to 0.945 m: the run starts at the
  plant's own trim while the controller's trim is nominal, so the thrust starts short and
  the height integral has to build up (linear estimate ≈ 1.8 s for mass ×1.2, table above).
- Motor lag ×1.3 (the case the 16-state design was chosen for): no change to stability or
  step metrics (T4 2.745 s, T5 3.094 s).
- No rotor reached a limit in any run.

Retuning decision (2026-12-20): no retuning after the
first look (all stable with large margins; the only A3 misses are a mismatch corner and
gust runs).

**Gate (2026-12-20, `python -m tools.step5_sweep gate --controller lqr`,
weights `config/lqr_weights.yaml` as above).** One row (T5, seed 6) was re-run and gave
the same numbers.

**30 of 30 runs stable: the step 6 gate passes.**

| Group | Scenario | Settings | Stable | Max tilt | Min z | Final pos err | Final ang err | Step metrics (settling / overshoot / ss error) | Sat |
|---|---|---|---|---|---|---|---|---|---|
| all effects | T3 | noise, wind random, mismatch random, seed 1 | yes | 4.61° | 0.998 m | 0.020 m | 2.18° | yaw: 0.944 s / 2.02 % / 0.025° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 2 | yes | 5.71° | 0.998 m | 0.054 m | 4.87° | yaw: 0.660 s / 1.66 % / 0.062° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 3 | yes | 5.20° | 0.998 m | 0.058 m | 5.19° | yaw: 1.224 s / 4.88 % / 0.077° miss | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 4 | yes | 3.59° | 0.999 m | 0.024 m | 1.64° | yaw: 0.730 s / 0.13 % / 0.019° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 5 | yes | 4.99° | 0.943 m | 0.050 m | 4.70° | yaw: 0.743 s / 0.51 % / 0.019° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 6 | yes | 5.24° | 0.928 m | 0.059 m | 4.25° | yaw: 0.904 s / 0.24 % / 0.038° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 7 | yes | 5.03° | 0.988 m | 0.036 m | 2.67° | yaw: 0.696 s / 1.87 % / 0.031° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 8 | yes | 4.59° | 0.999 m | 0.039 m | 2.49° | yaw: 0.768 s / 0.33 % / 0.014° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 9 | yes | 3.64° | 0.903 m | 0.041 m | 3.10° | yaw: 0.917 s / 0.18 % / 0.038° ok | 0.0 % |
| all effects | T3 | noise, wind random, mismatch random, seed 10 | yes | 4.48° | 1.000 m | 0.057 m | 1.80° | yaw: 1.096 s / 2.75 % / 0.023° miss | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 1 | yes | 4.60° | 1.000 m | 0.019 m | 2.59° | z: 2.994 s / 8.79 % / 0.02 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 2 | yes | 5.74° | 1.000 m | 0.054 m | 5.65° | z: 2.903 s / 5.05 % / 0.15 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 3 | yes | 5.12° | 1.000 m | 0.058 m | 4.27° | z: 3.013 s / 9.92 % / 0.08 cm miss | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 4 | yes | 3.68° | 1.000 m | 0.024 m | 1.46° | z: 3.034 s / 11.85 % / 0.05 cm miss | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 5 | yes | 5.02° | 1.000 m | 0.050 m | 3.87° | z: 2.313 s / 0.27 % / 0.07 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 6 | yes | 5.23° | 1.000 m | 0.059 m | 5.20° | z: 2.639 s / 0.13 % / 0.08 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 7 | yes | 5.18° | 1.000 m | 0.036 m | 2.24° | z: 2.583 s / 2.31 % / 0.06 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 8 | yes | 5.05° | 1.000 m | 0.039 m | 2.88° | z: 2.973 s / 7.68 % / 0.06 cm ok | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 9 | yes | 3.67° | 1.000 m | 0.042 m | 3.67° | z: 3.156 s / 0.02 % / 0.02 cm miss | 0.0 % |
| all effects | T4 | noise, wind random, mismatch random, seed 10 | yes | 4.52° | 1.000 m | 0.057 m | 1.49° | z: 2.940 s / 6.55 % / 0.06 cm ok | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 1 | yes | 12.10° | 0.999 m | 0.024 m | 2.58° | x: 4.006 s / 2.07 % / 1.23 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 2 | yes | 12.44° | 0.998 m | 0.051 m | 5.70° | x: 4.900 s / 3.06 % / 3.70 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 3 | yes | 11.39° | 0.998 m | 0.057 m | 4.31° | x: nan s / 3.31 % / 2.31 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 4 | yes | 11.95° | 1.000 m | 0.030 m | 1.46° | x: 4.089 s / 4.16 % / 1.04 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 5 | yes | 11.60° | 0.940 m | 0.049 m | 3.90° | x: nan s / 4.06 % / 2.69 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 6 | yes | 11.65° | 0.924 m | 0.061 m | 5.17° | x: nan s / 6.10 % / 5.08 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 7 | yes | 11.98° | 0.984 m | 0.036 m | 2.24° | x: nan s / 5.06 % / 2.51 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 8 | yes | 11.74° | 0.999 m | 0.038 m | 2.88° | x: 4.999 s / 6.81 % / 2.37 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 9 | yes | 12.12° | 0.900 m | 0.041 m | 3.66° | x: nan s / 5.10 % / 2.18 cm miss | 0.0 % |
| all effects | T5 | noise, wind random, mismatch random, seed 10 | yes | 11.19° | 1.000 m | 0.054 m | 1.50° | x: 2.561 s / 4.90 % / 0.78 cm ok | 0.0 % |

Summary (reported next to the gate, not part of it):
- T3 (yaw step, position held): attitude rows met in 8 of 10 runs (misses: seed 3 settles in
  1.224 s, seed 10 in 1.096 s); overshoot ≤ 4.88 %.
- T4: A3 rows met in 7 of 10 runs (misses: seed 3 overshoot 9.92 % but settles 3.013 s;
  seed 4 11.85 % / 3.034 s; seed 9 3.156 s); ss error 0.02–0.15 cm.
- T5: A3 rows met in 1 of 10 runs; ss error 0.78–5.08 cm, x still moving with the σ = 1 m/s
  gusts at 5 s (the A3 rows were written for the undisturbed step).
- Largest tilt 12.44°, lowest z 0.900 m (seed 9, a heavy plant: height dip at the start),
  largest final 3D position error 0.061 m. No rotor reached a limit in any of the 30 runs.
- Same seeds as the PID gate (C5: same gusts, noise and plants for each seed), on T3–T5 only.
  For reference, not a result (the comparison is step 7, on the evaluation suite): the PID
  met T4 in 6 of 10 (ss 0.20–4.61 cm) and T5 in 0 of 10 (ss 1.13–12.30 cm).

**Saved design (gate requirement).** `python -m tools.lqr_design --out matlab/lqr_design.npz`
(committed): A (16, 16), B (16, 4) of the plant; A_design (19, 19), B_design (19, 4), Q
(19, 19), R (4, 4), K (4, 19), P (19, 19), trim, and the weights-file text. For step 7 and
the MATLAB step.

## Part D: Evaluation (step 7)

### D0. Freeze record (2026-12-20, before any evaluation run)

The controllers are frozen as of 2026-12-20 (last changed at the step 6 gate). Every
evaluation run uses these settings and this code unchanged; any run after a change is labelled **[post-decision]**.

| File | SHA-256 |
|------|---------|
| `config/pid_gains.yaml` | `f4279ec41de23cc4160f7f7f35f9996d40e1c8ed7cf1bbe4e50cdc28edf874ad` |
| `config/lqr_weights.yaml` | `a5318057b9561ded4757e1a991e6d485e36b4fed1c532105229f3fa639eeef23` |
| `matlab/lqr_design.npz` | `b06137f90527233d21fb120c62f810a582ddd55289ebfa6a423fccdbc2f58c66` |
| `quadsim/controllers/cascade.py` | `fe65a9f174f8a4538b32af85e194cff34f98c1eec719050810738a228ca5038b` |
| `quadsim/controllers/lqr.py` | `39318e4596f7677a0596aa7693ea4fc226b02a265c184007709d7407123d4831` |
| `quadsim/controllers/pid.py` | `a1ed2613c48aaea0d28a36678d1001483436b545b10e5aeaee569b9160c5cc21` |

Each hash is the SHA-256 of the file as git stores it: text files with their line endings
as LF (Windows checkouts with `core.autocrlf` turn them into CRLF on disk, which changes a
plain file hash without changing the content). Check with
`git show HEAD:<file> | sha256sum`. The evaluation runner (step 7c) checks these hashes
before it runs and refuses if any differs.

**Note on this published version (2026-12-30):** comments in `pid_gains.yaml`,
`lqr_weights.yaml`, `cascade.py`, `lqr.py` and `pid.py` were tidied for publication, after the
evaluation. The copy of the weights file stored inside `lqr_design.npz` was updated to match. The
hashes above are of the tidied files, so they differ from the ones recorded on 2026-12-20. No
code, gain, weight or matrix changed.

### D1. Evaluation suite E1–E4 (2026-12-21, the one run)

Command: `python -m tools.evaluate --evaluation --out outputs/evaluation/table.md`
(controller files as frozen in D0; the freeze check passed). All effects on
(A0), each scenario's own seed (E1 501, E2 502, E3a 503, E3b 504, E4 505), physics 1 kHz,
controller 500 Hz. Metrics as Amendment 3 defines them; ✓ = meets the A3 limit.

| Scenario | Metric | Limit | PID | LQR |
|---|---|---|---|---|
| E1 | RMS tracking error | ≤ 0.1 m | 0.474 m ✗ | 0.149 m ✗ |
| E1 | max tracking error | ≤ 0.25 m | 0.797 m ✗ | 0.231 m ✓ |
| E1 | time any rotor saturated | ≤ 5 % | 0.0111 % ✓ | 0 % ✓ |
| E2 | RMS tracking error | ≤ 0.1 m | 0.819 m ✗ | 0.468 m ✗ |
| E2 | max tracking error | ≤ 0.25 m | 1.22 m ✗ | 0.854 m ✗ |
| E2 | time any rotor saturated | ≤ 5 % | 0.01 % ✓ | 0 % ✓ |
| E3a | peak position deviation | ≤ 0.2 m | 0.119 m ✓ | 0.0567 m ✓ |
| E3a | recovery time to 5 cm | ≤ 3 s | 2.17 s ✓ | 1.08 s ✓ |
| E3a | time any rotor saturated | ≤ 5 % | 0 % ✓ | 0 % ✓ |
| E3b | peak position deviation | ≤ 0.2 m | 0.141 m ✓ | 0.0737 m ✓ |
| E3b | time any rotor saturated | ≤ 5 % | 0 % ✓ | 0 % ✓ |
| E4 | x settling time | ≤ 4 s | 4.97 s ✗ | 2.93 s ✓ |
| E4 | x overshoot | ≤ 15 % | 0.436 % ✓ | 3.39 % ✓ |
| E4 | x steady-state error | ≤ 2 cm | 0.242 cm ✓ | 0.0217 cm ✓ |
| E4 | z settling time | ≤ 4 s | 3.39 s ✓ | 2.79 s ✓ |
| E4 | z overshoot | ≤ 15 % | 0.538 % ✓ | 2.93 % ✓ |
| E4 | z steady-state error | ≤ 2 cm | 0.318 cm ✓ | 0.0096 cm ✓ |
| E4 | yaw settling time | ≤ 1 s | 0.931 s ✓ | 0.745 s ✓ |
| E4 | yaw overshoot | ≤ 15 % | 0.189 % ✓ | 0.264 % ✓ |
| E4 | time any rotor saturated | ≤ 5 % | 0.15 % ✓ | 0.55 % ✓ |
| **all rows** | | | **2 of 5 scenarios pass** | **3 of 5 scenarios pass** |

Notes:
- **E1, E2 (moving setpoints): both controllers fail the tracking rows**; the LQR's errors
  are about 0.3 of the PID's on E1 (RMS 0.31, max 0.29) and 0.6–0.7 on E2 (RMS 0.57, max 0.70). Neither has reference feed-forward
  (Amendment 3, item 2), so both lag. On the first leg of E1 (t = 2.5–4 s, setpoint moving
  at 0.5 m/s in +x) the mean x error is −0.564 m for the PID (a lag of 1.13 s) and −0.203 m
  for the LQR (0.41 s); y and z errors are about 1 cm (PID) and 1 mm (LQR).
- **Why the PID lags so much:** the position loop is I-PD
  (step 5): P and D act on the measurement, so the setpoint enters only through the
  integral. On a ramp r = v t at steady state the integral must grow at kₚ v, so the error
  settles at e = (kₚ / kᵢ) v = (6.656 / 4.096) × 0.5 ≈ 0.81 m. E1's legs last 2 s, so the
  error is still growing towards that at each corner. On E2 the setpoint speed reaches
  0.89 m/s (x and y each peak at 0.63 m/s), where the same formula gives 1.4 m; the speed
  keeps changing, so that steady state is never reached, and the measured max is 1.22 m. I-PD was chosen to remove the overshoot of a
  step (C5); this is its cost on moving setpoints. The LQI acts on the position error
  directly, and its integral removes a steady ramp error over time.
- **E3a, E3b (gusts): both pass every row; the LQR's peak deviation is about half the PID's**
  (step gust 0.057 vs 0.119 m; random gusts 0.074 vs 0.141 m) and it recovers in half the
  time (1.08 vs 2.17 s).
- **E4 (combined step): the PID misses one row, x settling 4.97 s against ≤ 4 s.** Its x
  creeps in slowly (0.864 m at 3 s after the step, 0.944 m at 4 s, 0.981 m at 5 s), the
  integral tail of the I-PD loop. In the step 5 tuning (T5, x step alone) it settled in
  3.55 s; why it is slower in E4 (z and yaw steps at the same time, a different seed) was
  not investigated. **The PID has less overshoot** (x 0.44 vs 3.39 %, z 0.54 vs 2.93 %);
  all four overshoots are well inside the 15 % limit.
- Saturation is small for both (≤ 0.55 % of any run); the LQR saturates more in E4 (0.55 vs
  0.15 %).

### D2. Monte Carlo E5 (2026-12-21, the one run)

Command: `python -m tools.monte_carlo --evaluation --out outputs/monte_carlo/table.md`
(freeze check passed). 300 runs per controller, seeds 1000–1299, the same
plant, start offset, gusts and noise per seed for both (A4, Amendment 3 item 8). Per-run data:
`outputs/monte_carlo/runs_pid.csv`, `runs_lqr.csv`.

| Controller | Successes | Rate | 95 % Wilson interval | Pass (≥ 95 %) | Errors | Failed seeds |
|---|---|---|---|---|---|---|
| PID | 217 / 300 | 72.3 % | 67.0–77.1 % | ✗ | 0 | 1000, 1001, 1002, 1006, 1010, 1017, 1018, 1024, 1026, 1034, 1035, 1038, 1048, 1051, 1052, 1056, 1057, 1061, 1067, 1068, … (83 in all) |
| LQR | 300 / 300 | 100.0 % | 98.7–100.0 % | ✓ | 0 | none |

LQR: no failures; rule of three: failure rate < 1.0 % at 95 %.

Same seeds, paired (descriptive): both succeed 217, only PID 0, only LQR 83, both fail 0.

| | PID | LQR |
|---|---|---|
| Runs failing: final error > 0.1 m / tilt > 45° / z < 0 | 83 / 0 / 0 | 0 / 0 / 0 |
| Final position error: median / 95th percentile / max | 0.074 / 0.149 / 0.204 m | 0.031 / 0.071 / 0.091 m |
| Largest tilt in any run | 13.8° | 19.3° |
| Lowest z in any run | 0.392 m | 0.507 m |
| Largest saturation in any run | 0.38 % | 1.02 % |

Notes:
- **The PID fails the A4 rule (72.3 %, 95 % CI 67.0–77.1 %); the LQR passes (100 %, CI
  98.7–100 %; failure rate < 1 % at 95 % by the rule of three).**
- Every PID failure is the final-position condition alone, with final errors of 0.100 to
  0.204 m; no PID run came near losing stability (tilt ≤ 13.8°, z ≥ 0.39 m). The LQR tilts
  further (19.3° vs 13.8°): it reacts harder.
- The PID final error is barely correlated with any drawn quantity (largest: mass, r =
  −0.18, lighter plants doing worse; every offset and other factor |r| ≤ 0.10).
- **Diagnostic [post-decision], not used for any change:** PID seeds 1000, 1001 and 1002
  replayed with the same plant, offset and noise but no wind: final errors 0.007, 0.014 and
  0.012 m instead of 0.125, 0.109 and 0.116 m, the gusty errors almost all horizontal. So
  the PID failures are gust displacement at the moment of judging (t = 10 s), not slow
  settling: in still air it is within 1.4 cm by then. This matches D1, where the PID's
  gust deviation is about twice the LQR's.

### D3. Control effort, E1–E4 [post-decision, descriptive] (2026-12-21)

Not pre-registered: control effort was planned as part of the comparison, but A3 has no row for
it, so these numbers have no pass limit and the measure was chosen after the evaluation run.
From the saved D1 runs (no new runs): `python -m tools.control_effort`.
RMS deviation = RMS over control steps and rotors of ω_cmd − ω_trim (nominal trim
1900.86 rad/s); RMS activity = RMS of the change in ω_cmd from one control step to the next.

| Scenario | PID RMS deviation | LQR RMS deviation | PID RMS activity | LQR RMS activity |
|---|---|---|---|---|
| E1 | 412 rad/s (21.7 %) | 91 rad/s (4.8 %) | 697 rad/s | 131 rad/s |
| E2 | 411 rad/s (21.6 %) | 90 rad/s (4.7 %) | 693 rad/s | 130 rad/s |
| E3a | 410 rad/s (21.6 %) | 90 rad/s (4.7 %) | 694 rad/s | 130 rad/s |
| E3b | 410 rad/s (21.6 %) | 90 rad/s (4.7 %) | 693 rad/s | 131 rad/s |
| E4 | 414 rad/s (21.8 %) | 124 rad/s (6.5 %) | 695 rad/s | 129 rad/s |

Notes:
- **The PID's command effort is about 4.5× the LQR's and almost the same in every scenario**
  (hover in gusts or a figure-8), so it is sensor noise passed to the motors, not
  manoeuvring.
- **Source: the PID altitude loop's derivative.** Splitting the E3b commands into the
  virtual channels (δv = J δω, J the mixer linearised at trim), the RMS rotor-speed share
  from thrust is 373 rad/s for the PID against 34 for the LQR (τx 112 vs 59, τy 112 vs 59,
  τz 62 vs 7). The altitude D term differences the measured z (σ = 1 mm, A5 Amendment 1)
  at 500 Hz with no filter: σ(ż estimate) = √2 × 0.001 / 0.002 ≈ 0.71 m/s, times
  k_d = 7.8 s⁻¹ ≈ 5.5 m/s² of noise in the acceleration demand (about 0.56 g). The LQR
  low-pass filters its velocity estimate (τ = 0.03 s, chosen in step 6), so it passes far
  less. The motor lag (τ ≈ 65 ms) smooths most of this before it reaches the thrust, and
  PID saturation stays ≤ 0.15 % (D1), so no pass/fail in D1/D2 depends on it.
- A derivative filter on the PID's outer loops would be the usual fix; it is **not** added
  (the controllers are frozen, D0), and is recorded as a limitation of this PID.

### D4. Gain and phase margins (2026-12-21)

Command: `python -m tools.margins --out outputs/margins/table.md` (Bode plot
`outputs/margins/bode.png`). Method as Amendment 3 item 9: continuous linear hover model,
loop broken at the plant input in the virtual inputs [T, τx, τy, τz], one channel at a time
with the others closed. PID loops: hand-built L(s) (`quadsim/margins.py`), checked
against the 16-state linear model to 1e-4 at 8 frequencies; LQR loops: from the saved LQI
design (19 states), checked by the closed-loop poles and the MIMO determinant identity.
Frozen gains (D0). Reported, not pass/fail.

PID (hand-built loops):

| Loop | Gain crossover | Phase margin | PM with ZOH (1 ms) | Delay margin | Upper GM | Lower GM | Closed loop stable |
|---|---|---|---|---|---|---|---|
| altitude (T) | 7.22 rad/s | 43.2° | 42.8° | 104.5 ms | ∞ | 0.14 (-17.0 dB) | yes |
| roll, position mode (tau_x) | 29.66 rad/s | 64.1° | 62.4° | 37.7 ms | ∞ | 0.15 (-16.2 dB) | yes |
| roll, attitude mode (tau_x) | 30.01 rad/s | 63.6° | 61.9° | 37.0 ms | ∞ | none | yes |
| yaw (tau_z) | 29.65 rad/s | 62.1° | 60.4° | 36.6 ms | ∞ | none | yes |

LQR (LQI design, one virtual channel broken, the others closed):

| Loop | Gain crossover | Phase margin | PM with ZOH (1 ms) | Delay margin | Upper GM | Lower GM | Closed loop stable |
|---|---|---|---|---|---|---|---|
| T | 8.42 rad/s | 70.0° | 69.5° | 145.2 ms | ∞ | 0.09 (-20.7 dB) | yes |
| tau_x | 77.41 rad/s | 66.5° | 62.0° | 15.0 ms | ∞ | 0.04 (-28.1 dB) | yes |
| tau_y | 77.21 rad/s | 66.5° | 62.1° | 15.0 ms | ∞ | 0.04 (-28.1 dB) | yes |
| tau_z | 12.61 rad/s | 69.8° | 69.1° | 96.6 ms | ∞ | none | yes |

Effect of the zero-order hold (Amendment 3 item 9), as a 1 ms delay e^(−jω × 1 ms):
- Phase margin: the "PM with ZOH" column (cost ω_gc × 1 ms: 0.4–4.4°).
- Gain margin: every upper GM above is ∞ only because the continuous model's phase never
  reaches −180° at high frequency. With the delay, the PID altitude loop's phase crosses
  −180° at 112 rad/s, giving an upper GM of 106 (+40.5 dB). Every other loop crosses at
  about 1550 rad/s, at the 500 Hz controller's Nyquist frequency (1571 rad/s), where a
  half-sample delay is no longer a valid model of sampling; those GMs (22 for LQR τx/τy,
  64 for the PID roll and yaw loops, 139–201 for LQR T and τz) only say "large" and would
  need a discrete-time analysis.

Notes:
- **All eight loops are stable with phase margins of 43–70°** (42.8–69.5° with the ZOH).
  The lowest is the PID altitude loop (43.2°), the I-PD loop with its third pole at p = ωₙ.
- **The LQR closes its roll and pitch loops 2.6× faster than the PID** (gain crossover
  77 vs 30 rad/s). The cost is delay tolerance: delay margin 15.0 ms against 37.7 ms, and
  4.4° of phase lost to the ZOH against 1.7°. **On this measure the PID is more robust**:
  unmodelled delay (sensor latency, estimation, computation) of more than 15 ms would
  destabilise the LQR's roll/pitch loop in this linear model.
- **Lower gain margins** come from the integrators: the loop phase dips below −180° at low
  frequency (Bode plot), so too little gain also destabilises (conditional stability).
  PID altitude 0.14, PID roll in position mode 0.15 (from the I-PD position loop; none in
  attitude mode), LQR 0.04–0.09; none for either yaw loop.
- **Link to the Monte Carlo:** the A4 spreads change the loop gains by k_T/m and k_T/I
  (k_Q/Izz for yaw): factors from 0.9/1.2 = 0.75 to 1.1/0.8 = 1.375. That is far inside
  every loop's gain margins (lower ≤ 0.15, upper ∞ in the model), which fits D2: no run of
  either controller lost stability, and every PID failure was a final-position miss.
- **The LQR's textbook guarantee** (PM ≥ 60°, GM range [½, ∞) per channel) holds for the
  continuous design model in the coordinates where R is diagonal: R = 4e-6 I in rotor-speed
  commands. The virtual channels mix rotors (J), so the guarantee does not cover them; the
  measured values meet it anyway (PM 66.5–70.0°, lower GMs ≤ 0.09). After the ZOH, τx/τy
  are at 62.0°. The guarantee also does not cover the sampled controller or its velocity
  estimate.
- **Limits of these numbers:** continuous linear model at hover; the PID's discrete
  differencing taken as an exact derivative, and the LQR's differenced and low-passed
  velocity estimate (τ = 0.03 s) not included in L (it would add lag to the LQR loops);
  saturation, clipping and the yaw rotation left out.

**Correction (2026-12-22, step 10, F3):** the LQR rows above describe the design
model with *measured* rotor speeds, not the controller that was flown, which *estimates* them
from its own commands. For the flown LQR (estimate and velocity filter included) the roll/pitch
values are crossover 38 rad/s, PM 54.0°, delay margin 24.8 ms; its lowest PM is 42.9° (T). The
rows are kept as logged. The PID rows are not affected. The notes above on the LQR's 15 ms, its
2.6× faster crossover and its PM ≥ 60° do not hold for the flown controller.

### D5. Comparison summary (all measures, this vehicle and these scenarios)

Every number from D1–D4 with its conditions there. ✓/✗ = pre-registered A3/A4 criterion;
rows without a mark have no pre-registered limit.

| Measure | PID | LQR (LQI) | Better here |
|---|---|---|---|
| E1 waypoint square, RMS / max tracking error (≤ 0.10 / 0.25 m) | 0.474 ✗ / 0.797 m ✗ | 0.149 ✗ / 0.231 m ✓ | LQR (both fail RMS) |
| E2 figure-8, RMS / max tracking error | 0.819 ✗ / 1.22 m ✗ | 0.468 ✗ / 0.854 m ✗ | LQR (both fail) |
| E3a step gust, peak deviation / recovery (≤ 0.2 m / 3 s) | 0.119 m ✓ / 2.17 s ✓ | 0.057 m ✓ / 1.08 s ✓ | LQR (both pass) |
| E3b random gusts, peak deviation (≤ 0.2 m) | 0.141 m ✓ | 0.074 m ✓ | LQR (both pass) |
| E4 x / z settling (≤ 4 s) | 4.97 ✗ / 3.39 s ✓ | 2.93 ✓ / 2.79 s ✓ | LQR |
| E4 x / z overshoot (≤ 15 %) | 0.44 / 0.54 % ✓ | 3.39 / 2.93 % ✓ | **PID** (both pass) |
| E4 yaw settling / overshoot (≤ 1 s / 15 %) | 0.931 s / 0.19 % ✓ | 0.745 s / 0.26 % ✓ | similar (both pass) |
| Saturation, largest in E1–E4 (≤ 5 %) | 0.15 % ✓ | 0.55 % ✓ | **PID** (both pass) |
| Scenarios meeting every row, E1–E4 | 2 of 5 | 3 of 5 | LQR |
| Monte Carlo success (≥ 95 %) | 72.3 % ✗ (CI 67.0–77.1 %) | 100 % ✓ (CI 98.7–100 %) | LQR |
| Monte Carlo largest tilt / final error median | 13.8° / 7.4 cm | 19.3° / 3.1 cm | PID gentler, LQR closer |
| Control effort, RMS ω_cmd − ω_trim (D3, descriptive) | ~410 rad/s (22 %) | 90–124 rad/s (5–6.5 %) | LQR |
| Phase margin, worst loop, with ZOH | 42.8° (altitude) | 62.0° (τx) | LQR |
| Roll/pitch delay margin | 37.7 ms | 15.0 ms | **PID** |

**Correction (2026-12-22, step 10, F3):** for the LQR as flown, the
roll/pitch delay margin is 24.8 ms and the worst PM with the ZOH is 42.5° (T), level with the
PID's 42.8°. The PID still tolerates more delay, by about 1.4× in simulation, not 2.5×.

### D6. Conclusion (2026-12-21)

Written after the one evaluation run; nothing was re-tuned. For **this simulated vehicle,
these scenarios, all effects on, and controllers without reference feed-forward**:

1. **The LQI met more of the pre-registered criteria**: 3 of 5 E1–E4 scenarios (PID 2) and
   the Monte Carlo rule (300 of 300 against the PID's 217 of 300). It held position about
   twice as tightly in gusts, tracked moving setpoints with a third to two-thirds of the
   PID's error, and settled the E4 step faster.
2. **Neither controller met the tracking criteria on moving setpoints.** Without
   feed-forward both lag; the PID lags far more because its I-PD position loop lets the
   setpoint act only through the integral (steady ramp error (kₚ/kᵢ)v ≈ 0.81 m at 0.5 m/s).
   That is a consequence of the I-PD structure chosen in step 5 to remove step overshoot,
   not of PID control in general.
3. **The PID's Monte Carlo failures were gust displacement at the instant of judging**, not
   loss of stability: no PID run exceeded 13.8° of tilt, and in still air (diagnostic
   replay) the same runs ended within 1.4 cm.
4. **Where the PID did better:** less overshoot (E4 0.4–0.5 % vs 2.9–3.4 %), less
   saturation (0.15 % vs 0.55 %), gentler attitude (largest Monte Carlo tilt 13.8° vs
   19.3°), and a lower roll/pitch crossover with 2.5× the delay margin (37.7 vs 15.0 ms).
   The LQR's tighter regulation comes from a faster attitude loop, which makes it the more
   sensitive of the two to unmodelled delay.
5. **The PID's high control effort** (about 4.5× the LQR's) came from one design detail, an
   unfiltered derivative in the altitude loop acting on position noise, not from the PID
   structure as such.
6. **Both are stable with margin**: phase margins 43.2–70.0° in the continuous model
   (42.8–69.5° with the ZOH's 1 ms), and the Monte Carlo parameter spreads (loop-gain factors 0.75–1.375)
   lie well inside every loop's gain margins.

Not claimed: that LQR is better than PID in general; anything about real flight or hardware.
E1–E4 are one seed each (single realisations); only E5 has a sample size.

**Correction (2026-12-22, step 10, F3):** in points 4 and 6, "2.5× the
delay margin (37.7 vs 15.0 ms)" becomes 1.5× (37.7 vs 24.8 ms) in the linear model and 1.4×
(34.5 vs 24.5 ms) in simulation, and the LQR's phase margins become 42.9–54.0°. The direction of
both conclusions is unchanged.

## Part E: MATLAB cross-check (step 8)

### E0. Pre-registered pass criteria (2026-12-21, before K_MATLAB exists)

Recorded before `matlab/design_lqr.m` was
written or run. The design checked is the frozen LQI design (`matlab/lqr_design.npz`, D0),
exported unchanged by `python -m tools.matlab_io export` to `matlab/lqr_problem.mat`.

1. **Gain agreement.** Measure: max |K_MATLAB − K_Python| / max |K_Python| (the largest
   entry-wise gap over the largest gain; a per-entry relative gap is not used because some
   gains are near zero). **Pass if ≤ 1 × 10⁻⁶.** Why that value: the rounding error of a
   Riccati solve is roughly cond(P) × ε = 1.8 × 10¹⁰ × 2.2 × 10⁻¹⁶ ≈ 4 × 10⁻⁶ in the worst
   case, and is usually much smaller. Check: `python -m tools.matlab_io compare --tolerance 1e-6`.
2. **Identical simulation results.** E1–E4 run once with each K (`python -m tools.matlab_io
   crosscheck --evaluation`), same seeds and effects as D1. **Pass if every scored row has
   the same pass/fail verdict and every metric agrees to 3 significant figures** (the
   precision D1 reports). Bit-identical output is not required: K differing in its last
   digits changes the floating-point results.
3. Also reported, not pass/fail: closed-loop pole gap, MATLAB's `allmargin` phase margins
   against D4 (no ZOH), and a linear step response.

These runs use evaluation scenarios after the decision, so they are **post-decision**: logged,
never used to re-tune.

### E1. Gain agreement and margins (2026-12-21)

`matlab/design_lqr.m` (MATLAB with Control System Toolbox, `[K, S, P] = lqr(A, B, Q, R)`
on the exported 19-state LQI problem), saved K, S, P to `matlab/lqr_gain.mat`. Gain check
on that file: `python -m tools.matlab_io compare --tolerance 1e-6`.

| Measure | Value | E0 criterion |
|---|---|---|
| max \|K_MATLAB − K_Python\| | 5.81 × 10⁻⁸ (at K[3, 2]: rotor 4, state z; largest gain 3.37 × 10³) | – |
| max \|ΔK\| / max \|K_Python\| | **1.72 × 10⁻¹¹** | ≤ 1 × 10⁻⁶ **✓ pass** |
| largest entry-wise relative gap | 4.73 × 10⁻¹⁰ | reported only |
| max closed-loop pole gap | 4.88 × 10⁻¹⁰ rad/s | reported only |
| Riccati solution, max \|S_MATLAB − P_Python\| / max \|P_Python\| | 1.30 × 10⁻¹³ | reported only |

The agreement is about five orders of magnitude better than the rounding bound
cond(P) × ε ≈ 4 × 10⁻⁶ used to set the tolerance (a worst case, not an expected value).

Closed-loop poles from MATLAB (19): slowest pair −2.133 ± 1.099j (ζ 0.889); fastest
−37.79 ± 36.24j and −37.70 ± 36.15j, the worst damping, **ζ = 0.722**, as in C6. Pairs repeat
because the x and y axes are symmetric.

Margins from MATLAB's `allmargin` on the MATLAB version of the loop at the plant input
(one virtual channel broken, others closed; continuous model, no ZOH), against Python
(`tools.margins.margin_report`, delay 0, D4 method):

| Channel | PM MATLAB / Python | Gain crossover [rad/s] | Delay margin [ms] | Lower GM (at rad/s) | Upper GM |
|---|---|---|---|---|---|
| T | 70 / 70.02° | 8.42 / 8.417 | 145 / 145.2 | 0.0923 (1.51) / 0.0923 (1.509) | none listed / ∞ |
| τx | 66.5 / 66.47° | 77.4 / 77.41 | 15 / 14.99 | 0.0394 (7.41) / 0.0394 (7.412) | none listed / ∞ |
| τy | 66.5 / 66.48° | 77.2 / 77.21 | 15 / 15.03 | 0.0395 (7.41) / 0.0395 (7.408) | none listed / ∞ |
| τz | 69.8 / 69.82° | 12.6 / 12.61 | 96.6 / 96.62 | none / none | none listed / ∞ |

Every MATLAB value equals Python's to the 3 significant figures MATLAB printed. `allmargin`
lists only the low-frequency (lower) gain margins: the continuous loops' phase never reaches
−180° at high frequency, which Python reports as an upper GM of ∞.

### E2. Linear closed-loop x step, and why it differs from E4 (2026-12-21)

`design_lqr.m` part 5: the closed loop x' = (A − BK) x of the 19-state LQI design model,
released from x = −1 m (equivalent to a 0 → 1 m x-setpoint step, since the controller acts on
x − x_ref and the integral states start at 0), `initial` then `stepinfo` (2 % band, final
value 1). Plot `matlab/step_x.png`. Reported only, not pass/fail.

**Linear model: 2 % settling 2.82 s, overshoot 43.7 %.** E4 (D1), LQR x: 2.93 s, 3.39 %.

The overshoot differs by more than ten times. The simulated LQRController has two deliberate
nonlinearities that A − BK leaves out (`config/lqr_weights.yaml`, step 6): the position error
is clipped to ±0.3 m per axis, and an axis integrates only while |error| ≤ 0.2 m
(`integral_band`). **Diagnostic [post-decision, tuning suite, not used to re-tune]**
(2026-12-21): T5 (x step 0 → 1 m, no effects, no wind), LQR, with those settings removed by
temporary copies of the weights file:

| LQRController settings | 2 % settling | Overshoot |
|---|---|---|
| as frozen (clip 0.3 m, band 0.2 m) | 3.09 s | 3.1 % |
| no integral band (clip 0.3 m) | 3.74 s | 29.8 % |
| no clip (band 0.2 m) | 1.87 s | 6.2 % |
| neither | 3.14 s | 40.6 % |
| linear model (MATLAB, above) | 2.82 s | 43.7 % |

With neither nonlinearity the simulation is within 3.1 points of the linear overshoot; the rest
fits the 500 Hz sampling, the velocity filter (τ = 0.03 s) and rotor-command saturation, which
the linear model also leaves out. **The integral band is what keeps the frozen LQR's overshoot
small**: without it the position-error integral winds up over the whole 1 m approach. So the
linear step response describes small steps (well inside 0.2 m) but not the 1 m steps of
T5/E4.

### E3. Same simulation results with K_MATLAB [post-decision] (2026-12-21)

Command: `python -m tools.matlab_io crosscheck --evaluation`. E1–E4 once with K_Python and
once with K_MATLAB (`matlab/lqr_gain.mat`), everything else as D1 (frozen settings, all
effects, seeds 501–505). Largest differences between the two runs of each scenario:

| Scenario | max \|Δposition\| [m] | max \|Δangle\| [rad] | max \|Δrotor command\| [rad/s] | max \|Δmetric\| | Same pass/fail | Same to 3 s.f. |
|---|---|---|---|---|---|---|
| E1 | 2.36 × 10⁻¹³ | 5.75 × 10⁻¹³ | 4.58 × 10⁻⁹ | 7.84 × 10⁻¹⁴ | yes | yes |
| E2 | 2.08 × 10⁻¹² | 1.44 × 10⁻¹² | 6.02 × 10⁻⁹ | 1.36 × 10⁻¹² | yes | yes |
| E3a | 4.46 × 10⁻¹⁴ | 2.14 × 10⁻¹³ | 4.30 × 10⁻⁹ | 1.09 × 10⁻¹⁴ | yes | yes |
| E3b | 1.18 × 10⁻¹³ | 2.48 × 10⁻¹³ | 5.51 × 10⁻⁹ | 8.74 × 10⁻¹⁵ | yes | yes |
| E4 | 9.67 × 10⁻¹³ | 1.87 × 10⁻¹² | 1.40 × 10⁻⁸ | 3.31 × 10⁻¹¹ | yes | yes |

(Δmetric in each metric's display unit: m, s, cm or %.) **E0 item 2: PASS.** Not bit-identical,
as expected from gains that differ in the 11th significant figure; the largest position gap is
2 pm (E2), far below anything the scores resolve.

### E4. Gate (2026-12-21)

**Step 8 gate passed.** Gain agreement 1.72 × 10⁻¹¹ ≤ 1 × 10⁻⁶ (E1); E1–E4 give the same
verdicts and the same metrics to 3 s.f. with either gain (E3). Committed: `matlab/design_lqr.m`,
`matlab/lqr_problem.mat` (export), `matlab/lqr_gain.mat` and `matlab/step_x.png`
(script outputs). No controller was changed; the freeze check still passes.

## Part F: Simulated delay (step 10, extension) [post-decision]

### F0. Prediction and method (fixed 2026-12-22, before any run with a delay)

**Status: fixed on 2026-12-22**, before the
first PID or LQR run with a delay.

**Question.** D4 calculated how much extra delay each loop can take from a linear model. Does
the nonlinear simulation lose stability at that delay?

**Set-up.** Frozen controllers (D0), not told about the delay and not re-tuned. The delay sits
between controller and motors: a command computed at t is applied from t + delay. All four
rotor commands are delayed together. The evaluation suite is not used.

**F1, small kick at hover (tests the prediction).** Start at hover with a 1° error on roll,
pitch and yaw; perfect sensing, no wind, 20 s; delays 0 to 60 ms in 1 ms steps. A run is
stable if the largest angle in 18–20 s is smaller than in 2–4 s and smaller than 1°. The
critical delay is midway between the last delay of the unbroken stable run and the next one.

| | Smallest D4 delay margin | Less 1 ms for the zero-order hold = prediction | Agrees if within ±20 % |
|---|---|---|---|
| PID | 36.6 ms (yaw) | 35.6 ms | 28.5–42.7 ms |
| LQR | 15.0 ms (roll/pitch) | 14.0 ms | 11.2–16.8 ms |

Reasons it might disagree, listed in advance: D4 delays one channel at a time but here all four
are delayed; D4 leaves out the LQR's velocity filter (extra lag) and the PID's sampled
derivative (about 1 ms extra lag on the D terms); D4 has no PID pitch loop, only roll.

**F2, T5 with noise and random gusts (descriptive, no pass limit).** Seeds 1–10, delays 0 to
40 ms in 5 ms steps, no parameter mismatch, judged by the step 5 stability rule (C5). Expected:
the LQR starts losing runs at a smaller delay than the PID.

Whatever comes out is reported. No gain is changed afterwards.

### F1. Small kick at hover (2026-12-22)

Freeze check passed:
`python -m tools.delay_sweep kick`. Method as F0. Largest angle in 2–4 s ("early") and 18–20 s
("late"). Selected rows; the command prints all 61.

| Delay [ms] | PID early / late [deg] | PID stable | LQR early / late [deg] | LQR stable |
|---|---|---|---|---|
| 0 | 0.0381 / 9.76e-10 | yes | 0.0159 / 2.58e-13 | yes |
| 5 | 0.0375 / 9.76e-10 | yes | 0.0157 / 4.16e-13 | yes |
| 10 | 0.0369 / 9.77e-10 | yes | 0.0155 / 3.49e-13 | yes |
| 14 | 0.0365 / 9.78e-10 | yes | 0.0153 / 3.76e-13 | yes |
| 15 | 0.0364 / 9.78e-10 | yes | 0.0153 / 4.6e-13 | yes |
| 20 | 0.0359 / 9.81e-10 | yes | 0.0152 / 3.27e-13 | yes |
| 23 | 0.0356 / 9.83e-10 | yes | 0.0621 / 1.21e-07 | yes |
| 24 | 0.0355 / 9.84e-10 | yes | 0.21 / 0.028 | yes |
| 25 | 0.0354 / 9.86e-10 | yes | 1.9 / 22.9 | NO |
| 26 | 0.0353 / 9.87e-10 | yes | 12.9 / 67.7 | NO |
| 30 | 0.0345 / 9.99e-10 | yes | 601 / 1.62e+04 | NO |
| 33 | 0.0347 / 4.7e-09 | yes | 1.13e+03 / 1.76e+04 | NO |
| 34 | 0.0951 / 0.00013 | yes | 1.42e+03 / 2.26e+04 | NO |
| 35 | 0.362 / 22.7 | NO | 523 / 4.4e+04 | NO |
| 36 | 3.3 / 21.8 | NO | 1.52e+03 / 1.24e+04 | NO |
| 40 | 39.1 / 41.2 | NO | 1.32e+03 / 1.64e+05 | NO |

| | Predicted (F0) | Simulated critical delay | Gap | Within ±20 %? |
|---|---|---|---|---|
| PID | 35.6 ms | 34.5 ms | −3.1 % | **yes** |
| LQR | 14.0 ms | 24.5 ms | +75.0 % | **no** |

The PID prediction held, and yaw grew first (0.36° early at 35 ms, against 0.11° in roll and
pitch), which is the loop D4 gave the smallest margin. **The LQR prediction failed**: it takes
much more delay than D4 said. Beyond the threshold the angles are only a sign of tumbling; the
model is not meaningful there.

### F2. T5 with noise and random gusts (2026-12-22, descriptive)

`python -m tools.delay_sweep t5`, same code, seeds 1–10, step 5 stability rule.

| Delay [ms] | PID stable | PID largest tilt [deg] | LQR stable | LQR largest tilt [deg] |
|---|---|---|---|---|
| 0 | 10 of 10 | 7.7 | 10 of 10 | 12.4 |
| 5 | 10 of 10 | 7.7 | 10 of 10 | 12.4 |
| 10 | 10 of 10 | 7.8 | 10 of 10 | 12.4 |
| 15 | 10 of 10 | 7.8 | 10 of 10 | 12.6 |
| 20 | 10 of 10 | 7.9 | 10 of 10 | 14.1 |
| 25 | 10 of 10 | 7.9 | 0 of 10 | 23.4 |
| 30 | 10 of 10 | 7.7 | 0 of 10 | 179.2 |
| 35 | 0 of 10 | 28.7 | 0 of 10 | 179.7 |
| 40 | 0 of 10 | 72.9 | 0 of 10 | 179.6 |

As expected in F0, the LQR loses runs at a smaller delay: between 20 and 25 ms, against 30 to
35 ms for the PID. Both ranges contain the F1 values, so noise, gusts and a 1 m step did not
visibly shift the thresholds at this 5 ms resolution.

### F3. Why the LQR prediction failed (2026-12-22, diagnosis after seeing F1)

`python -m tools.delay_diagnosis`. D4 broke the loop of the design model, u = −Kx, which feeds
back the real rotor speeds. The flown controller has no such measurement: it runs the motor
model on its own commands. A delay between controller and motors makes a rotor-speed
measurement late, but not that estimate. The reasons listed in F0 did not include this.

**Check 1, margins recalculated** (linear model; "estimated, yes" is the flown controller):

| Channel | Rotor speeds | Velocity filter | Gain crossover | Phase margin | Delay margin | Lower GM |
|---|---|---|---|---|---|---|
| T | measured (D4) | no | 8.4 rad/s | 70.0° | 145.2 ms | 0.092 |
| T | estimated | no | 6.4 rad/s | 52.9° | 144.1 ms | 0.124 |
| T | estimated | yes | 6.7 rad/s | 42.9° | 111.2 ms | 0.121 |
| tau_x | measured (D4) | no | 77.4 rad/s | 66.5° | 15.0 ms | 0.039 |
| tau_x | estimated | no | 37.7 rad/s | 53.3° | 24.7 ms | 0.130 |
| tau_x | estimated | yes | 38.0 rad/s | 54.0° | 24.8 ms | 0.150 |
| tau_y | measured (D4) | no | 77.2 rad/s | 66.5° | 15.0 ms | 0.039 |
| tau_y | estimated | no | 37.6 rad/s | 53.3° | 24.7 ms | 0.131 |
| tau_y | estimated | yes | 38.0 rad/s | 54.0° | 24.8 ms | 0.150 |
| tau_z | measured (D4) | no | 12.6 rad/s | 69.8° | 96.7 ms | none |
| tau_z | estimated | no | 9.0 rad/s | 51.9° | 101.1 ms | none |
| tau_z | estimated | yes | 9.0 rad/s | 51.9° | 101.1 ms | none |

With measured rotor speeds and no filter this method reproduces D4 (tested against `lqr_loop`).
The velocity filter hardly changes roll and pitch, but takes 10° of phase margin off T.

**Check 2, simulation with the true rotor speeds given to the LQR** (F1 method, delays 0–30 ms):

| LQR version | Linear margin less 1 ms | Simulated critical delay | Gap |
|---|---|---|---|
| true rotor speeds (the D4 loop) | 14.0 ms | 13.5 ms | −4 % |
| estimated rotor speeds (as flown) | 23.8 ms | 24.5 ms | +3 % |

Both versions match their own linear margin, so the linear method was sound and D4 had been
applied to the wrong loop. The 23.8 ms figure was calculated after F1, so it explains the result
and is not a prediction. The pre-registered LQR prediction stays recorded as failed.

**Consequences.** Correction notes added to D4, D5 and D6. No E1–E5 result, gain or pass/fail
changes: margins were never pass/fail. The MATLAB margins (E1) cross-check the same design loop
as D4, so agreement between two tools could not reveal this.

**Limits.** Delay sits only between controller and motors, is constant, and is the same for all
rotors. A late sensor reading was not simulated. One vehicle with nominal parameters: a wrong
motor time constant in the estimate was not tested with a delay. Resolution 1 ms (F1), 5 ms (F2).

### F4. Gate (2026-12-22)

**Step 10 gate passed.** 677 tests pass; F1 and F2 logged, including the failed LQR prediction.
No controller was changed.
