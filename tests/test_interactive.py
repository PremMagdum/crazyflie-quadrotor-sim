"""Tests for the interactive mode (tools/live_sim.py and tools/interactive.py)."""

import math

import numpy as np
import pytest

from quadsim.disturbances import random_wind
from tools.live_sim import (DT_CONTROL, DT_PHYSICS, LEASH, MAX_CATCH_UP, START, GustStream,
                            LiveSim)


def fly(sim, seconds, stick=(0, 0, 0, 0)):
    for _ in range(round(seconds * 50)):
        sim.stick = np.array(stick, dtype=float)
        sim.advance(1 / 50)


@pytest.mark.parametrize("controller", ["lqr", "pid"])
def test_same_flight_as_the_normal_simulator(controller):
    # T5 is a 1 m x step from hover with no effects: moving the target there must give the same
    # states, bit for bit, as tools.run_scenario.
    from tools.run_scenario import run

    _, states, commands, _ = run("T5", controller=controller, save=False)
    sim = LiveSim(controller)
    sim.target.position = np.array([1.0, 0.0, 1.0])
    for i in range(1, 501):
        sim._control_step(sim.plant)
        assert np.array_equal(sim.x, states[2 * i])
        assert np.array_equal(sim.command, commands[2 * i - 1])


def test_gust_stream_matches_random_wind():
    stream = GustStream(1.0, 1.0, DT_PHYSICS, np.random.default_rng(5))
    expected = random_wind(200, DT_PHYSICS, 1.0, 1.0, np.random.default_rng(5))
    assert np.allclose([stream.next() for _ in range(200)], expected, rtol=0, atol=1e-14)


def test_time_keeps_up_with_the_wall_clock():
    sim = LiveSim()
    for _ in range(60):
        sim.advance(1 / 60)
    assert sim.t == pytest.approx(1.0, abs=1.01 * DT_CONTROL)


def test_a_long_freeze_is_not_simulated_in_one_go():
    sim = LiveSim()
    sim.advance(10.0)
    assert sim.t <= MAX_CATCH_UP + 1e-9


@pytest.mark.parametrize("stick, axis", [((1, 0, 0, 0), 0), ((0, 1, 0, 0), 1),
                                         ((0, 0, 1, 0), 2)])
def test_vehicle_follows_the_stick(stick, axis):
    sim = LiveSim()
    fly(sim, 1.5, stick)
    moved = sim.x[:3] - START
    assert moved[axis] > 0.3
    assert np.abs(np.delete(moved, axis)).max() < 0.05


def test_forward_is_relative_to_yaw():
    sim = LiveSim()
    sim.target.yaw = math.pi / 2                        # facing +y
    fly(sim, 0.5, (1, 0, 0, 0))
    assert sim.target.position[1] == pytest.approx(0.5, abs=0.01)
    assert sim.target.position[0] == pytest.approx(0.0, abs=1e-9)


def test_target_stays_on_its_leash_and_above_the_floor():
    sim = LiveSim("pid")
    for _ in range(200):
        fly(sim, 0.02, (1, 1, -1, 0))
        assert np.linalg.norm(sim.target.position - sim.x[:3]) < LEASH + 0.05
    assert sim.target.position[2] >= 0.3 and sim.crash is None


def test_switching_in_flight_keeps_hover():
    sim = LiveSim("lqr")
    fly(sim, 0.5)
    sim.switch_controller()
    fly(sim, 1.0)
    assert sim.controller_name == "pid"
    assert np.linalg.norm(sim.x[:3] - START) < 1e-3


def test_payload_changes_the_plant_not_the_controller():
    sim = LiveSim()
    sim.toggle_payload()
    assert sim.plant.mass == pytest.approx(1.2 * sim.nominal.mass)
    assert sim.controller.params.mass == sim.nominal.mass


def test_crash_stops_the_run_and_reset_clears_it():
    sim = LiveSim()
    sim.x[2] = 1e-4
    sim.x[5] = -3.0
    sim.advance(0.05)
    assert sim.crash == "hit the ground"
    t = sim.t
    sim.advance(0.05)
    assert sim.t == t
    sim.reset()
    assert sim.crash is None and np.array_equal(sim.x[:3], START)


def test_same_seed_same_flight():
    flights = []
    for _ in range(2):
        sim = LiveSim(seed=7)
        sim.toggle_noise()
        sim.next_wind(), sim.next_wind()
        sim.shove()
        fly(sim, 0.5)
        flights.append(sim.x)
    assert np.array_equal(*flights)


@pytest.fixture
def app(monkeypatch):
    """The real window code, drawing to memory instead of the screen."""
    pytest.importorskip("pygame")
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    import pygame

    from tools.interactive import App

    yield App(LiveSim())
    pygame.quit()


def test_keys_do_what_the_help_says(app):
    import pygame

    def press(key):
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=key))
        app.tick(0.02)

    press(pygame.K_TAB)
    assert app.sim.controller_name == "pid"
    press(pygame.K_g)
    assert app.sim.wind_name == "steady"
    press(pygame.K_n), press(pygame.K_m)
    assert app.sim.noisy and app.sim.payload
    press(pygame.K_SPACE)
    t = app.sim.t
    app.tick(0.02)
    assert app.paused and app.sim.t == t
    press(pygame.K_r)
    assert app.sim.t == 0.0
    press(pygame.K_ESCAPE)
    assert not app.running


def test_view_has_left_on_the_left_and_up_at_the_top(app):
    for _ in range(3):
        app.tick(0.02)
    size, here = app.screen.get_size(), app.camera.focus
    pixels, depth = app.camera.project(here + np.array([[0, 0, 0], [0, 0.5, 0], [0, 0, 0.5],
                                                        [0.5, 0, 0]]), size)
    assert pixels[1, 0] < pixels[0, 0]                  # +y (left) is further left
    assert pixels[2, 1] < pixels[0, 1]                  # up is higher on the screen
    assert depth[3] > depth[0]                          # forward is further away


def test_drawing_survives_a_crash_and_odd_cameras(app):
    app.sim.x[2], app.sim.x[5] = 1e-4, -3.0
    for pitch, distance in ((0.03, 1.0), (1.5, 15.0)):
        app.camera.pitch, app.camera.distance = pitch, distance
        app.tick(0.05)
    assert app.sim.crash
