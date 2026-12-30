"""Step 5f tests: the I-PD form of the PID (P on the MEASUREMENT, only I on the error).

    standard (default):        u = kp * e          + ki * integral - kd * dy/dt
    I-PD (p_on_measurement):   u = -kp * y         + ki * integral - kd * dy/dt

Bumpless start: on the FIRST call after construction or reset(), the integral is set to
kp * measurement / ki before anything else. Then -kp*y + ki*integral = 0: the output starts
from zero (the vehicle is assumed to start at rest, at its trim) instead of a huge -kp*y kick,
WHATEVER the setpoint is, so a setpoint step at the very first call is still an I-PD step.
The usual rule-1 integration then follows.

(Corrected 2026-12-18. The first spec set the integral to kp * setpoint / ki, which turned a
setpoint step at the first call, as in T4 and T5, back into a P-on-error kick: 15-18 %
overshoot instead of under 1 %. results.md C5.)

I-PD needs ki > 0 (without it nothing pulls y to the setpoint), so ki = 0 is refused.
"""

import math

import pytest

from quadsim.controllers.cascade import AltitudeLoop, PositionLoop
from quadsim.controllers.pid import PID
from quadsim.gains import load_pid_gains
from quadsim.params import load_vehicle

DT = 0.01
PARAMS = load_vehicle()


def ipd(kp=2.0, ki=0.5, kd=0.0, **kwargs):
    return PID(kp=kp, ki=ki, kd=kd, dt=DT, p_on_measurement=True, **kwargs)


# --- the switch --------------------------------------------------------------------------

def test_default_is_the_standard_form():
    pid = PID(kp=2.0, ki=0.0, kd=0.0, dt=DT)
    assert pid.p_on_measurement is False
    assert pid.update(setpoint=1.0, measurement=0.25) == pytest.approx(1.5)


def test_ipd_needs_integral_gain():
    with pytest.raises(ValueError):
        PID(kp=2.0, ki=0.0, kd=0.1, dt=DT, p_on_measurement=True)


# --- bumpless start ----------------------------------------------------------------------

def test_start_at_the_setpoint_gives_zero():
    # hovering at z = 2 m with setpoint 2 m: no kick
    pid = ipd(kp=23.4, ki=27.0, kd=7.8)
    assert pid.update(setpoint=2.0, measurement=2.0) == pytest.approx(0.0, abs=1e-12)


def test_setpoint_step_on_the_first_call_gives_no_p_kick():
    # setpoint 1 while y = 0.2 on the very first call: P and D give nothing new, only one
    # step of integral: ki * e * dt = 0.5 * 0.8 * 0.01 = 0.004
    pid = ipd(kp=2.0, ki=0.5, kd=0.3)
    assert pid.update(setpoint=1.0, measurement=0.2) == pytest.approx(0.004, rel=1e-9)


def test_first_call_sets_then_integrates():
    pid = ipd(kp=2.0, ki=0.5)
    pid.update(setpoint=1.0, measurement=0.2)
    # set to kp * y / ki = 0.8, then rule 1 adds e * dt = 0.8 * 0.01
    assert pid.integral == pytest.approx(0.8 + 0.008)


def test_reset_starts_bumpless_again():
    pid = ipd(kp=2.0, ki=0.5)
    for _ in range(5):
        pid.update(setpoint=1.0, measurement=0.0)
    pid.reset()
    assert pid.update(setpoint=3.0, measurement=3.0) == pytest.approx(0.0, abs=1e-12)
    pid.reset()
    assert pid.update(setpoint=3.0, measurement=1.0) == pytest.approx(0.5 * 2.0 * DT, rel=1e-9)


# --- what P on the measurement means -----------------------------------------------------

def test_setpoint_step_moves_only_the_integral():
    # at the setpoint, then the setpoint jumps by 1 with y unchanged: P and D do not move,
    # so the output changes only by ki * e * dt
    pid = ipd(kp=2.0, ki=0.5, kd=0.3)
    u0 = pid.update(setpoint=1.0, measurement=1.0)
    u1 = pid.update(setpoint=2.0, measurement=1.0)
    assert u1 - u0 == pytest.approx(0.5 * 1.0 * DT, rel=1e-9)


def test_measurement_change_moves_p_by_minus_kp():
    # setpoint fixed, y moves 1.0 -> 1.1: P part changes by -kp * 0.1, I by ki * (-0.1) * dt
    pid = ipd(kp=2.0, ki=0.5, kd=0.0)
    u0 = pid.update(setpoint=1.0, measurement=1.0)
    u1 = pid.update(setpoint=1.0, measurement=1.1)
    assert u1 - u0 == pytest.approx(-2.0 * 0.1 + 0.5 * (-0.1) * DT, rel=1e-9)


def test_derivative_still_on_measurement():
    pid = ipd(kp=2.0, ki=0.5, kd=0.3)
    u0 = pid.update(setpoint=1.0, measurement=1.0)
    u1 = pid.update(setpoint=1.0, measurement=1.01)
    # P: -2 * 0.01; I: 0.5 * (-0.01) * 0.01; D: -0.3 * 0.01 / 0.01
    assert u1 - u0 == pytest.approx(-0.02 - 0.00005 - 0.3, rel=1e-9)


def test_closed_loop_double_integrator_reaches_the_setpoint_without_overshoot():
    # y'' = u, the loop design from results.md C5 (zeta 0.8, wn 1.4, p = 1.4): a 1 m step
    zeta, wn, p = 0.8, 1.4, 1.4
    pid = PID(kp=wn**2 + 2 * zeta * wn * p, ki=wn**2 * p, kd=2 * zeta * wn + p, dt=0.002,
              p_on_measurement=True)
    y, v, peak = 0.0, 0.0, 0.0
    pid.update(setpoint=0.0, measurement=0.0)              # start at rest at the old setpoint
    for _ in range(5000):                                  # 10 s
        u = pid.update(setpoint=1.0, measurement=y)
        v += u * 0.002
        y += v * 0.002
        peak = max(peak, y)
    assert y == pytest.approx(1.0, abs=0.005)
    assert peak < 1.02                                     # linear model: 0.3 % overshoot


def test_anti_windup_still_applies():
    pid = ipd(kp=1.0, ki=1.0, out_min=-0.1, out_max=0.1)
    pid.update(setpoint=0.0, measurement=0.0)              # bumpless start, integral 0
    before = pid.integral
    for _ in range(50):
        u = pid.update(setpoint=10.0, measurement=0.0)     # big positive error, saturated
    assert u == pytest.approx(0.1)
    # once saturated with e > 0 it stops integrating: far less than 50 * 10 * dt = 5
    assert pid.integral - before < 0.5


# --- the loops pass the switch on --------------------------------------------------------

def test_altitude_loop_ipd_switch():
    loop = AltitudeLoop((23.4, 27.0, 7.8), 0.002, PARAMS, accel_max=5.0,
                        p_on_measurement=True)
    assert loop.z_PID.p_on_measurement is True
    assert AltitudeLoop((9.0, 0.0, 4.8), 0.002, PARAMS).z_PID.p_on_measurement is False


def test_altitude_loop_ipd_step_at_the_start_has_no_kick():
    # T4: at 1 m, setpoint 2 m from the first call: thrust starts at m g (+ one integral step)
    loop = AltitudeLoop((23.4, 27.0, 7.8), 0.002, PARAMS, accel_max=5.0,
                        p_on_measurement=True)
    T = loop.update(2.0, 1.0, 0.0, 0.0)
    assert T == pytest.approx(PARAMS.mass * (PARAMS.gravity + 27.0 * 1.0 * 0.002), rel=1e-9)


def test_altitude_loop_ipd_starts_at_weight():
    # hovering at 2 m with setpoint 2 m, level: thrust = m g, no kick on the first call
    loop = AltitudeLoop((23.4, 27.0, 7.8), 0.002, PARAMS, accel_max=5.0,
                        p_on_measurement=True)
    T = loop.update(2.0, 2.0, 0.0, 0.0)
    assert T == pytest.approx(PARAMS.mass * PARAMS.gravity, rel=1e-9)


def test_position_loop_ipd_switch():
    g = {"x": (5.1, 2.7, 3.6), "y": (5.1, 2.7, 3.6)}
    loop = PositionLoop(g, 0.002, PARAMS, accel_max=3.0, tilt_max=math.radians(20),
                        p_on_measurement=True)
    assert loop.x_PID.p_on_measurement is True and loop.y_PID.p_on_measurement is True


# --- the gains file says which form each loop uses ---------------------------------------

def test_gains_file_form_defaults_to_pid(tmp_path):
    g = load_pid_gains()
    assert g["altitude_form"] in ("pid", "ipd")
    f = tmp_path / "g.yaml"
    f.write_text("altitude:\n  z: [9.0, 0.0, 4.8]\n", encoding="utf-8")
    assert load_pid_gains(f)["altitude_form"] == "pid"
    assert load_pid_gains(f)["position_form"] == "pid"


def test_gains_file_reads_ipd(tmp_path):
    f = tmp_path / "g.yaml"
    f.write_text("altitude:\n  z: [23.4, 27.0, 7.8]\n  form: ipd\n"
                 "position:\n  x: [1, 1, 1]\n  y: [1, 1, 1]\n  form: ipd\n", encoding="utf-8")
    g = load_pid_gains(f)
    assert g["altitude_form"] == "ipd" and g["position_form"] == "ipd"


def test_gains_file_rejects_unknown_form(tmp_path):
    f = tmp_path / "g.yaml"
    f.write_text("altitude:\n  z: [9.0, 0.0, 4.8]\n  form: pi-d\n", encoding="utf-8")
    with pytest.raises(ValueError):
        load_pid_gains(f)
