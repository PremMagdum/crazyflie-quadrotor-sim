"""Run one scenario from config/scenarios.yaml, then save plots, an animation and the data.

    python -m tools.run_scenario --list                  # what scenarios there are
    python -m tools.run_scenario check_tilt              # run one
    python -m tools.run_scenario T4 --controller open_loop --no-animation
    python -m tools.run_scenario T1 --controller pid --no-animation
    python -m tools.run_scenario E1 --evaluation         # evaluation suite: needs the flag
    python -m tools.run_scenario T4 --controller pid --effects all --seed 3
    python -m tools.run_scenario T5 --controller pid --effects all --wind random --seed 3
    python -m tools.run_scenario T4 --controller pid --mismatch mass=1.2
    python -m tools.run_scenario T4 --controller pid --mismatch random --seed 3

Everything goes in outputs/<scenario>/ (outputs/ is not committed):
    states.png     the 12 rigid-body states
    tracking.png   reference (dashed) vs actual
    rotors.png     rotor speed commands vs actual speeds
    animation.gif  3D animation
    run.npz        times, states, commands, refs, wind (load with np.load)

Controllers:
    open_loop  hold the hover trim command, plus the scenario's `open_loop` offset
    pid        the cascaded PID, gains from config/pid_gains.yaml (or --gains FILE).
               Attitude mode (T1-T3): attitude loop -> rate loop, hover thrust.
               Position mode (T4, T5, E1-E5): the full cascade, position loop -> attitude
               loop -> rate loop, with the altitude loop for the thrust. While the position
               gains are still null, position mode falls back to height control only
               (attitude held level, x and y not controlled) and prints a note.
    lqr        the LQR (step 6d): K computed on the fly from config/lqr_weights.yaml with the
               controller's (nominal) parameters, so it always matches the file. Position
               mode only: T1/T2 are refused (results.md A5 Amendment 2); T3 runs as a yaw
               step while holding the start position.

Non-ideal effects (step 5; results.md A0 and A5 Amendment 1):
    effects  none: perfect sensing.  all: sensor noise on the measured position, angles and
             rates (config/sensors.yaml). Motor lag and saturation are always in the plant.
    wind     none, a step gust or random gusts (quadsim/disturbances.py)
    seed     needed whenever something random is on. One seed drives both the wind and the
             noise, through two SEPARATE random streams (np.random.SeedSequence(seed).spawn(2)),
             so switching the noise on or off does not change the gusts, and vice versa.
By default these come from the scenario in config/scenarios.yaml. For tuning and check
scenarios they can be overridden with --effects, --wind and --seed (tuning seeds must be 1-99,
results.md A0). Evaluation scenarios cannot be overridden: they are frozen.

Parameter mismatch (step 5e; the plant differs, the controller keeps the nominal values):
    --mismatch mass=1.2,k_thrust=0.9   fixed factors (keys: mass, inertia, k_thrust, k_torque,
                                       motor_time_constant; inertia=f scales all three)
    --mismatch random                  factors drawn as in results.md A4 (needs a seed; uses a
                                       third stream from the same seed, so the wind and noise
                                       are the same as without mismatch)
Not allowed on evaluation scenarios: results.md A0 tests mismatch only in the Monte Carlo (E5).

For an attitude-mode scenario the step metrics of each stepped angle are printed next to the
pre-registered targets (results.md A3: 2 % settling <= 1.0 s, overshoot <= 15 %).
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np

from quadsim.controllers.cascade import (AltitudeLoop, AltitudeModeController, AttitudeLoop,
                                         AttitudeModeController, PositionLoop,
                                         PositionModeController, RateLoop)
from quadsim.controllers.lqr import LQRController
from quadsim.gains import DEFAULT_GAINS_FILE, load_pid_gains
from quadsim.lqr_weights import DEFAULT_WEIGHTS_FILE, load_lqr_weights
from quadsim.metrics import step_metrics
from quadsim.mismatch import random_mismatch, scaled_params
from quadsim.params import load_vehicle
from quadsim.plant import hover_trim
from quadsim.disturbances import random_wind, step_wind
from quadsim.scenarios import load_all, load_scenario
from quadsim.sensors import load_noise, measure
from quadsim.sim import simulate
from tools.animate import animate
from tools.lqr_design import design as lqr_design
from tools.plots import plot_rotors, plot_states, plot_tracking

CONTROLLERS = ["open_loop", "pid", "lqr"]
DEFAULT_OUTPUT = Path("outputs")
DT_CONTROL = 0.002                          # 500 Hz, results.md A0 (the simulate() default)
DT_PHYSICS = 0.001                          # 1 kHz, results.md A0 (the simulate() default)
TUNING_SEEDS = range(1, 100)                # results.md A0: tuning runs use seeds 1-99
# --wind on a tuning or check run uses the same gusts as the evaluation scenarios E3a / E3b
STANDARD_WIND = {
    "step": {"kind": "step", "start": 2.0, "velocity": [2.0, 0.0, 0.0]},
    "random": {"kind": "random", "sigma": 1.0, "time_constant": 1.0},
}

# results.md A3, attitude step rows (T1-T3)
ATTITUDE_TARGETS = {"settling_time": 1.0, "overshoot_pct": 15.0}
# results.md A3: altitude step row (T4) and position step row (T5, x and y)
ALTITUDE_TARGETS = {"settling_time": 3.0, "overshoot_pct": 10.0, "ss_error": 0.02}
POSITION_TARGETS = {"settling_time": 4.0, "overshoot_pct": 15.0, "ss_error": 0.02}
ANGLE_KEYS = {"roll_deg": 0, "pitch_deg": 1, "yaw_deg": 2}      # scenario key -> angle index


def make_controller(name, scenario, params, gains_path=DEFAULT_GAINS_FILE,
                    weights_path=DEFAULT_WEIGHTS_FILE, lqr_gain=None):
    """Build the controller callable, controller(t, x) -> omega_cmd (see quadsim/sim.py).

    lqr_gain: optional K (4, n) to use instead of the one computed from the weights file
              (step 8: run MATLAB's K). Must have the same shape as the computed K.
    """
    if name == "open_loop":
        _, omega_trim = hover_trim(params, scenario.start_position)
        omega_cmd = omega_trim + scenario.open_loop_offset

        def open_loop(t, x):
            return omega_cmd

        return open_loop
    if name == "pid":
        return make_pid(scenario, params, gains_path)
    if name == "lqr":
        return make_lqr(scenario, params, weights_path, lqr_gain)
    raise ValueError(f"unknown controller {name!r}; choose from {CONTROLLERS}")


def make_lqr(scenario, params, weights_path, lqr_gain=None):
    """The LQR for this scenario: K from the weights file, LQRController settings from it too.

    Refuses attitude-mode scenarios that command a roll or pitch (T1, T2): a full-state LQR
    always regulates position (results.md A5 Amendment 2). Other attitude-mode scenarios (T3)
    run with the position held at the scenario's reference position.
    """
    end = scenario.reference(scenario.duration)
    if scenario.mode == "attitude" and (end.roll != 0.0 or end.pitch != 0.0):
        raise ValueError(f"{scenario.name}: the LQR is not run on roll/pitch attitude steps "
                         "(results.md A5 Amendment 2: T1/T2 not applicable)")
    weights = load_lqr_weights(weights_path)
    missing = [k for k in ("velocity_filter_tau", "position_error_max") if weights[k] is None]
    if missing:
        raise ValueError(f"no LQR controller setting(s) {', '.join(missing)} yet: fill in the "
                         f"nulls under controller: in {weights_path}")
    d = lqr_design(params, weights)
    K = d["K"]
    if lqr_gain is not None:
        lqr_gain = np.asarray(lqr_gain, dtype=float)
        if lqr_gain.shape != K.shape:
            raise ValueError(f"lqr_gain has shape {lqr_gain.shape}; the design's K is {K.shape}")
        K = lqr_gain

    def setpoint(t):
        sp = scenario.reference(t)
        return np.asarray(sp.position, dtype=float), sp.yaw

    return LQRController(K, d["omega_trim"], params, setpoint, DT_CONTROL,
                         velocity_filter_tau=weights["velocity_filter_tau"],
                         position_error_max=weights["position_error_max"],
                         integral_band=(math.inf if weights["integral_band"] is None
                                        else weights["integral_band"]))


def make_pid(scenario, params, gains_path):
    """The cascaded PID for this scenario, built from the gains file.

    attitude mode (T1-T3): attitude loop -> rate loop, hover thrust.
    position mode: the full cascade (PositionModeController). If the position gains are
    still null, only the height is controlled (AltitudeModeController, attitude held level).
    """
    if scenario.mode not in ("attitude", "position"):
        raise ValueError(f"unknown scenario mode {scenario.mode!r}")
    gains = load_pid_gains(gains_path)
    needed = [("rate", "rate"), ("attitude", "attitude"),
              ("attitude_rate_max", "attitude.rate_max")]
    if scenario.mode == "position":
        needed += [("altitude", "altitude.z"), ("altitude_accel_max", "altitude.accel_max")]
    for key, loop in needed:
        if gains[key] is None:
            raise ValueError(f"no {loop} gains yet: fill in the nulls in {gains_path}")

    attitude_loop = AttitudeLoop(gains["attitude"], DT_CONTROL, gains["attitude_rate_max"])
    rate_loop = RateLoop(gains["rate"], DT_CONTROL)

    if scenario.mode == "attitude":
        def attitude_setpoint(t):
            sp = scenario.reference(t)
            return np.array([sp.roll, sp.pitch, sp.yaw])

        return AttitudeModeController(attitude_loop, rate_loop, params, attitude_setpoint)

    # "ipd" in the gains file: P on the measurement (step 5f); "pid" keeps the step-4 form
    altitude_form = {"p_on_measurement": True} if gains["altitude_form"] == "ipd" else {}
    position_form = {"p_on_measurement": True} if gains["position_form"] == "ipd" else {}

    altitude_loop = AltitudeLoop(gains["altitude"], DT_CONTROL, params,
                                 gains["altitude_accel_max"], **altitude_form)

    position_keys = [("position", "position.x / position.y"),
                     ("position_accel_max", "position.accel_max"),
                     ("position_tilt_max", "position.tilt_max")]
    missing = [name for key, name in position_keys if gains[key] is None]
    if missing:
        print(f"NOTE: no {', '.join(missing)} gains yet, so x and y are NOT controlled: the "
              "PID flies the height only, with the attitude held level.")

        def height_setpoint(t):
            sp = scenario.reference(t)
            return sp.position[2], np.array([0.0, 0.0, sp.yaw])

        return AltitudeModeController(altitude_loop, attitude_loop, rate_loop, params,
                                      height_setpoint)

    position_loop = PositionLoop(gains["position"], DT_CONTROL, params,
                                 gains["position_accel_max"], gains["position_tilt_max"],
                                 **position_form)

    def setpoint(t):
        sp = scenario.reference(t)
        return sp.position, sp.yaw

    return PositionModeController(position_loop, altitude_loop, attitude_loop, rate_loop,
                                  params, setpoint)


def attitude_step_report(scenario, times, states, commands, params):
    """Step metrics of every angle step in an attitude-mode scenario.

    Returns a list of dicts, one per stepped angle: {"angle", "at", "from", "to", "metrics",
    "saturated_pct"}. Angles in rad. The metrics use the data from the step time onward and the
    A3 steady-state window (the last 1 s).
    """
    report = []
    at_limit = np.any((commands <= params.omega_min) | (commands >= params.omega_max), axis=1)
    saturated_pct = 100.0 * np.mean(at_limit)
    for step in scenario.steps:
        for key, i in ANGLE_KEYS.items():
            if key not in step:
                continue
            at = step["at"]
            before = scenario.reference(at - 1e-9) if at > 0 else None
            y0 = (np.array([before.roll, before.pitch, before.yaw])[i] if before
                  else scenario.start_attitude[i])
            r = np.deg2rad(step[key])
            after = times >= at - 1e-12
            m = step_metrics(times[after], states[after, 6 + i], y0=y0, r=r, ss_window=1.0)
            report.append({"angle": key[:-4], "at": at, "from": y0, "to": r, "metrics": m,
                           "saturated_pct": saturated_pct})
    return report


def print_attitude_report(report):
    for row in report:
        m = row["metrics"]
        ok_settle = m["settling_time"] <= ATTITUDE_TARGETS["settling_time"]   # NaN -> False
        ok_over = m["overshoot_pct"] <= ATTITUDE_TARGETS["overshoot_pct"]
        print(f"  {row['angle']} step {np.degrees(row['from']):g} -> "
              f"{np.degrees(row['to']):g} deg at {row['at']:g} s:")
        print(f"    rise time 10-90 %: {m['rise_time']:.3f} s")
        print(f"    2 % settling time: {m['settling_time']:.3f} s   "
              f"(target <= {ATTITUDE_TARGETS['settling_time']:g} s: "
              f"{'pass' if ok_settle else 'FAIL'})")
        print(f"    overshoot:         {m['overshoot_pct']:.2f} %   "
              f"(target <= {ATTITUDE_TARGETS['overshoot_pct']:g} %: "
              f"{'pass' if ok_over else 'FAIL'})")
        print(f"    ss error (last 1 s): {np.degrees(m['ss_error']):.4f} deg")
        print(f"    any rotor at a limit: {row['saturated_pct']:.1f} % of the run")


def position_step_report(scenario, times, states, commands, params):
    """Step metrics of every position-axis step in a position-mode scenario.

    Returns a list of dicts, one per axis that changes at a step: {"axis", "at", "from", "to",
    "metrics", "saturated_pct"}. Positions in m. Same conventions as attitude_step_report.
    """
    report = []
    at_limit = np.any((commands <= params.omega_min) | (commands >= params.omega_max), axis=1)
    saturated_pct = 100.0 * np.mean(at_limit)
    for step in scenario.steps:
        if "position" not in step:
            continue
        at = step["at"]
        before = (scenario.reference(at - 1e-9).position if at > 0
                  else scenario.start_position)
        after_sp = np.array(step["position"], dtype=float)
        after = times >= at - 1e-12
        for i, axis in enumerate("xyz"):
            if after_sp[i] == before[i]:
                continue
            m = step_metrics(times[after], states[after, i], y0=before[i], r=after_sp[i],
                             ss_window=1.0)
            report.append({"axis": axis, "at": at, "from": float(before[i]),
                           "to": float(after_sp[i]), "metrics": m,
                           "saturated_pct": saturated_pct})
    return report


def print_position_report(report):
    for row in report:
        m = row["metrics"]
        target = ALTITUDE_TARGETS if row["axis"] == "z" else POSITION_TARGETS
        ok_settle = m["settling_time"] <= target["settling_time"]     # NaN -> False
        ok_over = m["overshoot_pct"] <= target["overshoot_pct"]
        ok_ss = m["ss_error"] <= target["ss_error"]
        print(f"  {row['axis']} step {row['from']:g} -> {row['to']:g} m at {row['at']:g} s:")
        print(f"    rise time 10-90 %: {m['rise_time']:.3f} s")
        print(f"    2 % settling time: {m['settling_time']:.3f} s   "
              f"(target <= {target['settling_time']:g} s: {'pass' if ok_settle else 'FAIL'})")
        print(f"    overshoot:         {m['overshoot_pct']:.2f} %   "
              f"(target <= {target['overshoot_pct']:g} %: {'pass' if ok_over else 'FAIL'})")
        print(f"    ss error (last 1 s): {100 * m['ss_error']:.3f} cm   "
              f"(target <= {100 * target['ss_error']:g} cm: {'pass' if ok_ss else 'FAIL'})")
        print(f"    any rotor at a limit: {row['saturated_pct']:.1f} % of the run")


def make_disturbances(scenario, n, dt, effects=None, wind=None, seed=None):
    """Build the wind array and the sensor for one run.

    Args:
        scenario: the Scenario
        n, dt:    number of physics steps and the physics step [s]
        effects:  None (use the scenario's), "none" or "all"
        wind:     None (use the scenario's), "none", "step" or "random" (STANDARD_WIND)
        seed:     None (use the scenario's) or an int

    Returns:
        (wind_array, sensor, info):
            wind_array: shape (n, 3) [m/s], or None for still air
            sensor:     callable sensor(x) -> x_meas, or None for perfect sensing
            info:       dict with the effects, wind spec and seed actually used
    """
    if scenario.suite == "evaluation_suite" and not (effects is wind is seed is None):
        raise PermissionError(f"{scenario.name} is an evaluation scenario: its effects, wind "
                              "and seed are frozen and cannot be overridden.")
    effects = scenario.effects if effects is None else effects
    if effects not in ("none", "all"):
        raise ValueError(f"effects must be 'none' or 'all', not {effects!r}")
    if wind is None:
        wind_spec = scenario.wind
    elif wind == "none":
        wind_spec = None
    elif wind in STANDARD_WIND:
        wind_spec = STANDARD_WIND[wind]
    else:
        raise ValueError(f"wind must be 'none', 'step' or 'random', not {wind!r}")
    seed = scenario.seed if seed is None else seed

    random_on = effects == "all" or (wind_spec is not None and wind_spec["kind"] == "random")
    if random_on and seed is None:
        raise ValueError(f"{scenario.name}: sensor noise or random wind is on, so a seed is "
                         "needed (--seed; tuning runs use 1-99)")
    if scenario.suite == "tuning_suite" and seed is not None and seed not in TUNING_SEEDS:
        raise ValueError(f"tuning runs use seeds 1-99 (results.md A0), not {seed}")

    wind_rng, noise_rng = (np.random.default_rng(s)
                           for s in np.random.SeedSequence(seed if seed is not None else 0)
                           .spawn(2))

    wind_array = None
    if wind_spec is not None:
        if wind_spec["kind"] == "step":
            wind_array = step_wind(n, dt, float(wind_spec["start"]), wind_spec["velocity"])
        elif wind_spec["kind"] == "random":
            wind_array = random_wind(n, dt, float(wind_spec["sigma"]),
                                     float(wind_spec["time_constant"]), wind_rng)
        else:
            raise ValueError(f"unknown wind kind {wind_spec['kind']!r}")

    sensor = None
    if effects == "all":
        levels = load_noise()
        sensor = lambda x: measure(x, levels, noise_rng)

    return wind_array, sensor, {"effects": effects, "wind": wind_spec, "seed": seed}


def random_plant(params, seed):
    """The results.md A4 random mismatch for one seed: (plant_params, factors).

    The draw uses child 2 of the seed's SeedSequence (children 0 and 1 are the wind and the
    sensor noise, see make_disturbances; child 3 is the Monte Carlo initial offset), so it
    never changes the wind or the noise of the same seed. factors is the dict returned by
    quadsim.mismatch.random_mismatch.
    """
    rng = np.random.default_rng(np.random.SeedSequence(seed).spawn(3)[2])
    return random_mismatch(params, rng)


def make_plant(scenario, params, mismatch, seed):
    """The plant's VehicleParams for a mismatch run, and a short description.

    Args:
        scenario: the Scenario
        params:   the nominal VehicleParams (the controller's)
        mismatch: None or "none" (plant = params), "random" (results.md A4 draw, needs seed), or
                  fixed factors as "name=value,name=value" (see the module docstring)
        seed:     the run's seed (or None)

    Returns:
        (plant_params, description); description is "" when there is no mismatch
    """
    if mismatch is None or mismatch == "none":
        return params, ""
    if scenario.suite == "evaluation_suite":
        raise PermissionError(f"{scenario.name}: parameter mismatch is tested only in the Monte "
                              "Carlo (results.md A0, A4), not in single evaluation runs.")
    if mismatch == "random":
        if seed is None:
            raise ValueError("--mismatch random needs a seed (--seed; tuning runs use 1-99)")
        if scenario.suite == "tuning_suite" and seed not in TUNING_SEEDS:
            raise ValueError(f"tuning runs use seeds 1-99 (results.md A0), not {seed}")
        plant, f = random_plant(params, seed)
        inertia = "/".join(f"{v:.3f}" for v in f["inertia"])
        return plant, (f"mismatch random: mass {f['mass']:.3f}, inertia {inertia}, "
                       f"k_T {f['k_thrust']:.3f}, k_Q {f['k_torque']:.3f}, "
                       f"tau {f['motor_time_constant']:.3f}")

    allowed = {"mass", "inertia", "k_thrust", "k_torque", "motor_time_constant"}
    factors = {}
    for item in mismatch.split(","):
        key, sep, value = item.partition("=")
        key = key.strip()
        if not sep or key not in allowed:
            raise ValueError(f"bad --mismatch item {item!r}: use name=factor with name one of "
                             f"{', '.join(sorted(allowed))}, or 'random'")
        factors[key] = float(value)
    if "inertia" in factors:
        factors["inertia"] = (factors["inertia"],) * 3
    text = ", ".join(f"{k} {v[0] if k == 'inertia' else v:g}" for k, v in factors.items())
    return scaled_params(params, **factors), f"mismatch {text}"


def describe_disturbances(info):
    """One short line for titles and print-outs, e.g. 'noise, wind random, seed 3'."""
    parts = ["noise" if info["effects"] == "all" else "perfect sensing"]
    if info["wind"] is not None:
        parts.append(f"wind {info['wind']['kind']}")
    if info["seed"] is not None:
        parts.append(f"seed {info['seed']}")
    return ", ".join(parts)


def reference_history(scenario, times):
    """The reference at every time, shape (len(times), 6): [x, y, z, roll, pitch, yaw]."""
    refs = np.zeros((len(times), 6))
    for i, t in enumerate(times):
        sp = scenario.reference(t)
        refs[i, 0:3] = sp.position
        refs[i, 3:6] = (sp.roll, sp.pitch, sp.yaw)
    return refs


def run(name, controller="open_loop", evaluation=False, animation=True,
        output_dir=DEFAULT_OUTPUT, speed=1.0, max_frames=None, gains_path=DEFAULT_GAINS_FILE,
        params=None, effects=None, wind=None, seed=None, plant_params=None, mismatch=None,
        save=True, weights_path=DEFAULT_WEIGHTS_FILE, lqr_gain=None, delay=0.0):
    """Run scenario `name` and save its outputs. Returns (times, states, commands, refs).

    params:  VehicleParams the CONTROLLER is built from; default load_vehicle().
    plant_params: VehicleParams for the PLANT (parameter mismatch, step 5e); default params.
             The run starts at the plant's own hover trim (really at rest).
    effects, wind, seed: override the scenario's (see make_disturbances); None keeps them.
    mismatch: None, "random" or "name=factor,..." (see make_plant); not with plant_params.
    save:    False = only simulate and return: no files, no print-out (for sweeps).
    lqr_gain: K (4, n) to run instead of the computed one (step 8, see make_controller).
    delay:   [s] delay from controller to motors (step 10, see quadsim/sim.py). Not allowed
             on evaluation scenarios: they were run once, without it.
    """
    scenario = load_scenario(name)
    if delay != 0.0 and scenario.suite == "evaluation_suite":
        raise PermissionError(f"{name} is an evaluation scenario: the delay study (results.md "
                              "Part F) uses only hover and the tuning suite.")
    if scenario.suite == "monte_carlo":
        raise PermissionError(f"{name} is the Monte Carlo (results.md A4): run it with "
                              "python -m tools.monte_carlo, not as a single run.")
    if scenario.suite == "evaluation_suite" and not evaluation:
        raise PermissionError(
            f"{name} is in the evaluation suite, which is never tuned against "
            "(results.md A2). Pass --evaluation (evaluation=True) only for a frozen controller.")
    n = round(scenario.duration / DT_PHYSICS)
    wind_array, sensor, info = make_disturbances(scenario, n, DT_PHYSICS, effects, wind, seed)
    if save:
        for note in warnings_for(scenario, controller):
            print("NOTE:", note)

    if params is None:
        params = load_vehicle()
    if plant_params is not None and mismatch not in (None, "none"):
        raise ValueError("give plant_params or mismatch, not both")
    mismatch_text = ""
    if plant_params is None:
        plant_params, mismatch_text = make_plant(scenario, params, mismatch, info["seed"])
    x0 = scenario.initial_state(plant_params)
    ctrl = make_controller(controller, scenario, params, gains_path, weights_path, lqr_gain)
    times, states, commands = simulate(x0, ctrl, plant_params, scenario.duration,
                                       dt_physics=DT_PHYSICS, dt_control=DT_CONTROL,
                                       wind=wind_array, sensor=sensor, delay=delay)
    refs = reference_history(scenario, times)
    if not save:
        return times, states, commands, refs

    out = Path(output_dir) / name
    out.mkdir(parents=True, exist_ok=True)
    effects_text = describe_disturbances(info) + ("; " + mismatch_text if mismatch_text else "")
    title = f"{name} [{controller}; {effects_text}]\n{scenario.description}"
    np.savez(out / "run.npz", times=times, states=states, commands=commands, refs=refs,
             wind=np.zeros((n, 3)) if wind_array is None else wind_array)
    plot_states(times, states[:, :12], title, out / "states.png")
    plot_tracking(times, states, refs, scenario.mode, title, out / "tracking.png")
    plot_rotors(times, states, commands, params.omega_min, params.omega_max, title,
                out / "rotors.png")
    if animation:
        animate(times, states, out / "animation.gif", refs=refs, params=params,
                title=f"{name} [{controller}]", speed=speed, max_frames=max_frames)

    print_summary(name, times, states)
    print(f"  effects: {effects_text}")
    if scenario.mode == "attitude" and controller != "open_loop":
        print_attitude_report(attitude_step_report(scenario, times, states, commands, params))
    if scenario.mode == "position" and controller != "open_loop":
        print_position_report(position_step_report(scenario, times, states, commands, params))
    print(f"Saved to {out}{'' if animation else ' (no animation)'}")
    return times, states, commands, refs


def warnings_for(scenario, controller):
    """Plain-English notes on what this run does NOT include yet."""
    notes = []
    if controller == "open_loop" and scenario.suite != "checks":
        notes.append("open_loop ignores the reference, so the vehicle will not follow it.")
    return notes


def print_summary(name, times, states):
    x_end = states[-1]
    print(f"{name}: {times[-1]:.3f} s, {len(times) - 1} physics steps")
    print(f"  final position [m]:    x={x_end[0]:+.6f}  y={x_end[1]:+.6f}  z={x_end[2]:+.6f}")
    print(f"  final attitude [deg]:  roll={np.degrees(x_end[6]):+.3f}  "
          f"pitch={np.degrees(x_end[7]):+.3f}  yaw={np.degrees(x_end[8]):+.3f}")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Run one scenario and save plots + GIF.")
    parser.add_argument("scenario", nargs="?", help="scenario name, e.g. T4 or check_tilt")
    parser.add_argument("--list", action="store_true", help="list the scenarios and stop")
    parser.add_argument("--controller", default="open_loop", choices=CONTROLLERS)
    parser.add_argument("--evaluation", action="store_true",
                        help="allow an evaluation-suite scenario (frozen controllers only)")
    parser.add_argument("--no-animation", action="store_true", help="skip the GIF (faster)")
    parser.add_argument("--speed", type=float, default=1.0,
                        help="GIF playback speed (1 = real time)")
    parser.add_argument("--out", default=str(DEFAULT_OUTPUT), help="output folder")
    parser.add_argument("--gains", default=str(DEFAULT_GAINS_FILE),
                        help="PID gains file (default config/pid_gains.yaml)")
    parser.add_argument("--effects", choices=["none", "all"],
                        help="override the scenario: sensor noise off (none) or on (all)")
    parser.add_argument("--wind", choices=["none", "step", "random"],
                        help="override the scenario's wind (step/random: the E3a/E3b gusts)")
    parser.add_argument("--mismatch",
                        help="plant mismatch: 'random' (A4 draw) or e.g. 'mass=1.2,k_thrust=0.9'")
    parser.add_argument("--seed", type=int,
                        help="seed for the noise and wind (tuning runs: 1-99)")
    args = parser.parse_args(argv)

    if args.list or args.scenario is None:
        for name, sc in load_all().items():
            print(f"  {name:15s} {sc.suite:17s} {sc.duration:5.1f} s  {sc.description}")
        return 0

    try:
        run(args.scenario, controller=args.controller, evaluation=args.evaluation,
            animation=not args.no_animation, output_dir=args.out, speed=args.speed,
            gains_path=args.gains, effects=args.effects, wind=args.wind, seed=args.seed,
            mismatch=args.mismatch)
    except (KeyError, PermissionError, ValueError, NotImplementedError) as error:
        print("ERROR:", error.args[0])
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
