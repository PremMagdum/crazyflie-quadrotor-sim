"""Performance metrics (step 4b onward). Definitions are the pre-registered ones in
results.md A3; do not change them without an amendment there.

step_metrics: rise time, settling time, overshoot and steady-state error of ONE signal's
response to ONE step. Used to measure each PID loop (T1-T5) and, later, the LQR.
"""

import numpy as np
from quadsim.controllers.cascade import wrap_angle


def step_metrics(t: np.ndarray, y: np.ndarray, y0: float, r: float,
                 band: float = 0.02, ss_window: float = 1.0) -> dict:
    """Step-response metrics of the signal y(t) after a step of its setpoint from y0 to r.

    The data must start AT the step: t[0] is the step time and every time returned is
    measured from t[0]. (For a step at t = 1 s, the caller slices the arrays first.)

    Args:
        t:  sample times, shape (n,) [s], increasing
        y:  the signal, shape (n,) (e.g. roll angle [rad], or z [m])
        y0: value before the step (the old setpoint)
        r:  value after the step (the new setpoint); r != y0. The step may be negative.
        band:      settling band as a fraction of the step size (0.02 = 2 %)
        ss_window: length of the final window for the steady-state error [s]

    Returns a dict with these keys:
        "rise_time":     [s] first time y reaches 90 % of the way from y0 to r, minus the
                         first time it reaches 10 %. NaN if it never reaches 90 %.
        "settling_time": [s] the earliest time t_s (from t[0]) such that
                         |y - r| <= band * |r - y0| at every sample from t_s to the end.
                         With samples: the time of the first sample after the LAST sample
                         outside the band (t[0] if no sample is ever outside).
                         NaN if the last sample is still outside the band.
        "overshoot_pct": how far y goes past r, as % of the step size |r - y0|;
                         0.0 if it never goes past r.
        "ss_error":      mean of |y - r| over the samples with t >= t[-1] - ss_window,
                         in the units of y (NOT a percentage)

    Note: working with the normalised signal  (y - y0) / (r - y0)  (0 before the step,
    1 at the setpoint) makes positive and negative steps the same problem.
    """

    y_array = np.array(y)
    y_normalised = (y_array - y0) / (r - y0)
    t_array = np.array(t)

    #settling time
    outside = np.where(np.abs(y_array - r) > band * np.abs(r - y0))[0]
    if np.size(outside) == 0:
        settling_time = 0.0
    elif outside[-1] == len(t_array) - 1:
        settling_time = np.nan
    else:
        settling_time = t_array[ outside[-1] + 1 ] - t_array[0]
    

    #overshoot
    overshoot = y_normalised[y_normalised > 1]
    if np.size(overshoot) == 0:
        overshoot_pct = 0.0
    else:
        overshoot_pct = (np.max(overshoot) - 1) * 100

    #ss error
    y_ss = y_array[t_array >= t_array[-1] - ss_window]
    ss_error = np.mean(np.abs(y_ss - r))

    #rise time
    reaches_10_index = np.argmax(y_normalised >= 0.1)
    reaches_90_index = np.argmax(y_normalised >= 0.9)
    rise_time = t_array[reaches_90_index] - t_array[reaches_10_index]
    past_90 = y_normalised[y_normalised >= 0.9]
    if np.size(past_90)==0:       #signal never reaches 0.9
        rise_time = np.nan

    dictionary = {"rise_time" : rise_time, 
                  "settling_time" : settling_time,
                  "overshoot_pct" : overshoot_pct,
                  "ss_error" : ss_error}
    return dictionary

# --- Step 5f: the stability check (results.md C5, pre-registered 2026-12-18) -------------
#
# "Stable" for the step 5 gate. The angle of the body z axis from vertical is the TILT:
#     cos(tilt) = cos(phi) * cos(theta)      (the (3, 3) entry of the rotation matrix R)
#
#   position mode (T4, T5):  tilt <= 45 deg at every sample, z >= 0 at every sample, and over
#                            the last 1 s: 3D position error <= 0.5 m and tilt <= 15 deg
#   attitude mode (T1-T3):   tilt <= 45 deg at every sample, and over the last 1 s each of
#                            roll, pitch, yaw within 15 deg of its setpoint (the yaw error
#                            wrapped, so 179 deg vs -179 deg is 2 deg). Position is not
#                            controlled in this mode, so z and the position error are reported
#                            but not used.
# "The last 1 s" = the samples with t >= t[-1] - 1.0, the same window as the A3 ss error.

TILT_LIMIT = np.deg2rad(45.0)          # [rad] whole run
FINAL_WINDOW = 1.0                     # [s]
FINAL_POSITION_LIMIT = 0.5             # [m]  position mode, last 1 s
FINAL_ANGLE_LIMIT = np.deg2rad(15.0)   # [rad] last 1 s: tilt (position mode), each angle error
                                       # (attitude mode)


def tilt_angle(phi, theta):
    """Angle between the body z axis and the vertical [rad], in [0, pi].

    Args:
        phi, theta: roll and pitch [rad]; floats or NumPy arrays of the same shape

    Returns:
        tilt [rad], same shape as the inputs. Examples: tilt_angle(0.2, 0.0) = 0.2;
        tilt_angle(0.3, 0.4) = arccos(cos 0.3 * cos 0.4).
    """

    cos_product = np.cos(phi) * np.cos(theta)
    clipped = np.clip(cos_product, -1.0, 1.0)
    tilt = np.arccos(clipped)
    return tilt


def stability_check(t: np.ndarray, states: np.ndarray, refs: np.ndarray, mode: str) -> dict:
    """Apply the pre-registered step 5 stability rule (above) to one run.

    Args:
        t:      sample times, shape (n,) [s]
        states: plant states, shape (n, 16) (or (n, 12)): uses x, y, z, phi, theta, psi
        refs:   references, shape (n, 6): [x, y, z, roll, pitch, yaw] [m, rad], as made by
                tools/run_scenario.reference_history
        mode:   "position" or "attitude" (which rule applies)

    Returns a dict:
        "max_tilt":             [rad] largest tilt over the whole run
        "min_z":                [m] lowest z over the whole run
        "final_position_error": [m] largest 3D position error over the last 1 s
        "final_tilt":           [rad] largest tilt over the last 1 s
        "final_angle_error":    [rad] largest |angle error| over the last 1 s, over all three
                                angles (yaw error wrapped into [-pi, pi))
        "stable":               bool, the rule for `mode` with the limits above
    All five numbers are computed in both modes; only "stable" depends on the mode.
    Raise ValueError for any other mode.
    """

    # max tilt
    phi = states[:, 6]
    theta = states[:, 7]
    max_tilt = np.max(tilt_angle(phi, theta))

    # min z
    min_z = np.min(states[:, 2])

    # extract last second states + references
    last_second = t[-1] - FINAL_WINDOW
    last = t >= last_second
    positions_last_sec = states[last, :3]    #x, y, z
    angles_last_sec = states[last, 6:9]     #phi, theta, psi

    ref_positions_last_sec = refs[last, :3]     #x, y, z
    ref_angles_last_sec = refs[last, 3:]           #phi, theta, psi

    # max final position error
    final_position_error = np.max(np.linalg.norm(positions_last_sec - ref_positions_last_sec,
                                                 axis=1))

    # final tilt (max tilt in last 1 sec)
    last_phi = angles_last_sec[:, 0]
    last_theta = angles_last_sec[:, 1]
    final_tilt = np.max(tilt_angle(last_phi, last_theta))

    # max final angle error
    angle_errors = np.array([angles_last_sec[:, 0] - ref_angles_last_sec[:, 0],
                            angles_last_sec[:, 1] - ref_angles_last_sec[:, 1],
                            wrap_angle(angles_last_sec[:, 2] - ref_angles_last_sec[:, 2])
                            ])

    final_angle_error = np.max(np.abs(angle_errors))

    #stability
    if mode == "position":
        stable = (final_tilt <= FINAL_ANGLE_LIMIT and max_tilt <= TILT_LIMIT
                  and min_z >= 0.0 and final_position_error <= FINAL_POSITION_LIMIT)
    elif mode == "attitude":
        stable = final_angle_error <= FINAL_ANGLE_LIMIT and max_tilt <= TILT_LIMIT
    else:
        raise ValueError(f"Mode selected:{mode} is not 'attitude' or 'position'.")


    stability_metrics = {"max_tilt": max_tilt,
                         "min_z": min_z,
                         "final_position_error": final_position_error,
                         "final_tilt": final_tilt,
                         "final_angle_error": final_angle_error,
                         "stable": stable
                        }

    return stability_metrics


# --- Step 7: evaluation metrics (results.md A3, A4 and Amendment 3) ----------------------
#
# Each function works on the arrays one run returns:
#     t       sample times, shape (n,) [s]
#     states  plant states, shape (n, 16): uses x, y, z (columns 0-2), phi, theta (6, 7)
#     refs    references, shape (n, 6): [x, y, z, roll, pitch, yaw] [m, rad]
# A diverged run may contain NaN; no function may raise because of that, and mc_success
# must then return success False.

MC_POSITION_TOLERANCE = 0.1    # [m] A4: final distance from the target for a success
RECOVERY_BAND = 0.05           # [m] A3: E3a recovery to within 5 cm


def tracking_error(states: np.ndarray, refs: np.ndarray) -> dict:
    """RMS and max 3D position error over the whole run (Amendment 3, item 5).

    Args:
        states: shape (n, 16) (or (n, 12)); uses the position columns 0-2 [m]
        refs:   shape (n, 6); uses the position columns 0-2 [m]

    Returns a dict:
        "rms": [m] sqrt of the mean, over all samples, of |position - reference|^2
        "max": [m] largest |position - reference| over all samples
    where |.| is the 3D (Euclidean) distance at one sample.
    """

    pos = states[:, :3]
    ref_pos = refs[:, :3]
    abs_error = abs(pos - ref_pos)

    # RMS
    square = 0.0
    mag_error = np.linalg.norm(abs_error, axis=1)
    for i in range(abs_error.shape[0]):
        square += mag_error[i] ** 2

    rms = np.sqrt(square / len(mag_error))

    # max position - reference
    max_pos = np.max(np.linalg.norm(abs_error, axis=1))

    # return dict
    tracking_error = {"rms": rms,
                      "max": max_pos}
    return tracking_error


def gust_metrics(t: np.ndarray, states: np.ndarray, refs: np.ndarray, onset: float,
                 band: float = RECOVERY_BAND) -> dict:
    """Peak 3D deviation from the reference after `onset`, and the recovery time
    (Amendment 3, items 3 and 4).

    The deviation at one sample is d = |position - reference position| (3D) [m].
    Only the samples with t >= onset are used, for both numbers.

    Args:
        t, states, refs: as at the top of this section
        onset: gust onset time [s] (E3a: 2.0; E3b: 0.0, i.e. the whole run)
        band:  recovery band [m]

    Returns a dict:
        "peak_deviation": [m] largest d over the samples with t >= onset
        "recovery_time":  [s] measured from onset: the time of the first sample after the
                          LAST sample (with t >= onset) where d > band, minus onset.
                          0.0 if no sample with t >= onset has d > band.
                          NaN if the last sample has d > band (never recovers).
    Same convention as the settling time in step_metrics.
    """

    pos = states[:, :3]
    ref_pos = refs[:, :3]

    rel = t >= onset
    t_array = t[rel]

    # peak deviation
    error = pos[rel] - ref_pos[rel]
    d = np.linalg.norm(error, axis=1)
    peak_deviation = np.max(d)

    # recovery time
    outside = np.where(d > band)[0]
    if np.size(outside) == 0:
        recovery_time = 0.0
    elif outside[-1] == len(t_array) - 1:
        recovery_time = np.nan
    else:
        recovery_time = t_array[outside[-1] + 1] - t_array[0]

    metrics = {"peak_deviation": peak_deviation,
               "recovery_time": recovery_time}
    return metrics


def mc_success(t: np.ndarray, states: np.ndarray, target: np.ndarray) -> dict:
    """The Monte Carlo success rule of results.md A4, for one run.

    Success = all three of:
      - at the end of the run (the last sample) the 3D distance from `target` is
        <= MC_POSITION_TOLERANCE
      - the tilt (tilt_angle above) never exceeds TILT_LIMIT (45 deg) at any sample
      - z is never below 0 at any sample

    Args:
        t, states: as at the top of this section
        target: the final position setpoint, shape (3,) [m] (E5: (1, 0, 2))

    Returns a dict:
        "final_position_error": [m] distance from target at the last sample
        "max_tilt":             [rad] largest tilt over the run
        "min_z":                [m] lowest z over the run
        "success":              bool (a plain Python bool). False if any of the numbers
                                above is NaN (a diverged run).
    """

    pos = states[:, :3]
    pos_error = np.linalg.norm(pos - target, axis=1)

    # final position error
    final_position_error = pos_error[-1]

    # max tilt
    phi = states[:, 6]
    theta = states[:, 7]
    max_tilt = np.max(tilt_angle(phi, theta))

    # min z
    min_z = np.min(pos[:, -1])

    # success
    if final_position_error <= MC_POSITION_TOLERANCE and max_tilt <= TILT_LIMIT and min_z >= 0:
        success = True
    else:
        success = False

    success = {"final_position_error": final_position_error,
               "max_tilt": max_tilt,
               "min_z": min_z,
               "success": success}
    return success


def wilson_interval(k: int, n: int, z: float = 1.96) -> tuple:
    """Wilson score interval for a success rate of k successes in n runs.

        p = k / n
        centre = (p + z^2 / (2n)) / (1 + z^2 / n)
        half   = z * sqrt(p (1 - p) / n + z^2 / (4 n^2)) / (1 + z^2 / n)

    Args:
        k: number of successes, 0 <= k <= n
        n: number of runs, n >= 1
        z: standard normal quantile (1.96 for a 95 % interval)

    Returns (low, high) = (centre - half, centre + half), both in [0, 1].
    Raise ValueError if n < 1 or k is outside [0, n].
    Example: wilson_interval(297, 300) is about (0.97102, 0.99659).
    """

    if n < 1 or k < 0 or k > n:
        raise ValueError(f"n must be greater than 1 and k must be between [0, n]")
    p = k / n
    centre = (p + z**2 / (2 * n)) / (1 + z**2 / n)
    half   = z * np.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / (1 + z**2 / n)

    low = np.clip(centre - half, 0.0, 1.0)
    high = np.clip(centre + half, 0.0, 1.0)
    return low, high


def kick_decay(t: np.ndarray, states: np.ndarray, kick: float, early: tuple,
               late: tuple) -> dict:
    """Did the wobble after a small kick at hover die away or grow? (step 10, results.md F0)

    The vehicle starts at hover with a small attitude error and should return to level with
    yaw 0. "Size" at one instant is the largest of |phi|, |theta|, |psi|. Compare the largest
    size in an early window with the largest size in a late one.

    Args:
        t:      sample times, shape (n,) [s]
        states: plant states, shape (n, 16): uses phi, theta, psi. Not changed.
        kick:   starting attitude error on each angle [rad]
        early:  (start, end) of the early window [s], both ends included
        late:   (start, end) of the late window [s], both ends included

    Returns a dict:
        "early":  [rad] largest size in the early window
        "late":   [rad] largest size in the late window
        "stable": bool (a plain Python bool), True only if late < early AND late < kick
                  (the second test catches an oscillation that has already grown to a large,
                  steady size before the early window starts).
    """

    angles = np.abs(states[:, 6:9])

    # largest early size in early window
    start_early, end_early = early
    largest_early = np.max(angles[(t >= start_early) & (t <= end_early)])

    # largest late size in late window
    start_late, end_late = late
    largest_late = np.max(angles[(t >= start_late) & (t <= end_late)])

    # stability
    if largest_late < largest_early and largest_late < kick:
        stable = True
    else:
        stable = False

    effect = {'early': largest_early,
              'late': largest_late,
              'stable': stable}
    return effect
