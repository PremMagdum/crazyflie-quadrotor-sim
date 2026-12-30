"""Fly the simulated quadrotor with the keyboard or a gamepad, in real time.

    pip install -r requirements-interactive.txt      # once: adds pygame
    python -m tools.interactive                      # start with the LQR
    python -m tools.interactive --controller pid

You move the green target; the controller flies the vehicle to it. Press H in the window for the
keys. A personal tool, not part of the project's results. The simulation
itself is in tools/live_sim.py; this file only reads inputs and draws.
"""

import argparse
import math
from collections import deque

import numpy as np
import pygame

from quadsim.dynamics import rotation_matrix
from tools.live_sim import LiveSim

FPS = 60
SIZE = (1100, 720)
DRAW_SCALE = 4.0                        # the vehicle is drawn 4x life size (it is 9 cm across)
TRAIL_SECONDS = 8
DEAD_ZONE = 0.15                        # gamepad stick movement ignored around the centre

SKY, FLOOR_LINE, FLOOR_AXIS = (24, 28, 36), (58, 66, 80), (96, 108, 128)
TEXT, DIM, WARN = (232, 236, 242), (150, 160, 176), (255, 120, 90)
COLOURS = {"pid": (76, 154, 255), "lqr": (244, 130, 62)}
TARGET, SHADOW, BODY, FRONT = (90, 220, 130), (12, 14, 18), (210, 216, 226), (240, 80, 80)

HELP = [
    ("W S A D", "target forward, back, left, right"),
    ("Up Down", "target height"),
    ("Left Right", "target yaw"),
    ("Tab", "switch between LQR and PID"),
    ("G", "wind: calm, steady 2 m/s, gusts"),
    ("N", "sensor noise on or off"),
    ("M", "+20 % mass, controller not told"),
    ("X", "shove the vehicle"),
    ("R", "reset to hover"),
    ("Space", "pause"),
    ("C", "camera: chase or fixed direction"),
    ("Mouse", "drag to turn the view, wheel to zoom"),
    ("H   Esc", "hide this help, quit"),
    ("Gamepad", "right stick: move the target"),
    ("", "left stick: height and yaw"),
    ("", "A switch, B reset, X shove, Y wind"),
]


class Camera:
    """A camera on a sphere round the point it looks at."""

    def __init__(self):
        self.turn = 0.0                 # [rad] round the vertical; 0 = from behind (-x side)
        self.pitch = math.radians(22)   # [rad] how far above the horizontal
        self.distance = 3.8             # [m]
        self.focus = np.array([0.0, 0.0, 1.0])
        self.chase = True

    def aim(self, focus, yaw):
        """Follow the vehicle smoothly; in chase mode also turn with its yaw."""
        self.focus = self.focus + 0.12 * (focus - self.focus)
        angle = self.turn + (yaw if self.chase else 0.0)
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        forward = np.array([c * math.cos(angle), c * math.sin(angle), -s])
        right = np.array([math.sin(angle), -math.cos(angle), 0.0])
        self.axes = np.array([right, np.cross(right, forward), forward])   # right, up, forward
        self.eye = self.focus - self.distance * forward

    def project(self, points, size):
        """World points (n, 3) -> pixels (n, 2) and depth (n,) [m] in front of the camera."""
        view = (np.atleast_2d(points) - self.eye) @ self.axes.T
        depth = view[:, 2]
        scale = 1.1 * size[1] / np.maximum(depth, 1e-6)
        return np.stack([size[0] / 2 + scale * view[:, 0],
                         size[1] / 2 - scale * view[:, 1]], axis=1), depth

    def segment(self, a, b, size, near=0.1):
        """Pixels of the part of line a-b in front of the camera, or None."""
        da, db = (np.array([a, b]) - self.eye) @ self.axes[2]
        if da < near and db < near:
            return None
        if da < near:
            a = a + (near - da) / (db - da) * (b - a)
        elif db < near:
            b = b + (near - db) / (da - db) * (a - b)
        return self.project(np.array([a, b]), size)[0]


class App:
    def __init__(self, sim, size=SIZE):
        pygame.init()
        pygame.display.set_caption("Quadrotor simulator: interactive mode")
        self.screen = pygame.display.set_mode(size, pygame.RESIZABLE)
        self.font = pygame.font.SysFont("segoeui", 17)
        self.big = pygame.font.SysFont("segoeui", 30, bold=True)
        self.sim, self.camera = sim, Camera()
        self.trail = deque(maxlen=TRAIL_SECONDS * FPS // 2)
        self.paused, self.help, self.running = False, True, True
        self.frame = 0
        self.pads = {}                  # gamepads by id; filled by JOYDEVICEADDED events
        self.actions = {
            pygame.K_TAB: sim.switch_controller, pygame.K_g: sim.next_wind,
            pygame.K_n: sim.toggle_noise, pygame.K_m: sim.toggle_payload,
            pygame.K_x: sim.shove, pygame.K_r: self.reset}
        self.buttons = {0: sim.switch_controller, 1: self.reset, 2: sim.shove,
                        3: sim.next_wind}   # Xbox A, B, X, Y

    def reset(self):
        self.sim.reset()
        self.trail.clear()

    # ---- input -----------------------------------------------------------------------------
    def handle(self, event):
        if event.type == pygame.QUIT:
            self.running = False
        elif event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                self.running = False
            elif event.key == pygame.K_SPACE:
                self.paused = not self.paused
            elif event.key == pygame.K_h:
                self.help = not self.help
            elif event.key == pygame.K_c:
                self.camera.chase = not self.camera.chase
            elif event.key in self.actions:
                self.actions[event.key]()
        elif event.type == pygame.JOYBUTTONDOWN and event.button in self.buttons:
            self.buttons[event.button]()
        elif event.type == pygame.JOYDEVICEADDED:
            pad = pygame.joystick.Joystick(event.device_index)
            self.pads[pad.get_instance_id()] = pad
        elif event.type == pygame.JOYDEVICEREMOVED:
            self.pads.pop(event.instance_id, None)
        elif event.type == pygame.MOUSEMOTION and event.buttons[0]:
            self.camera.turn -= 0.006 * event.rel[0]
            self.camera.pitch = float(np.clip(self.camera.pitch + 0.006 * event.rel[1],
                                              0.03, 1.5))
        elif event.type == pygame.MOUSEWHEEL:
            self.camera.distance = float(np.clip(self.camera.distance * 0.9**event.y, 1, 15))

    def read_stick(self):
        """Forward, left, up, yaw left, each -1..1, from the keyboard plus the first gamepad."""
        keys = pygame.key.get_pressed()

        def pair(plus, minus):
            return float(keys[plus]) - float(keys[minus])

        stick = np.array([pair(pygame.K_w, pygame.K_s), pair(pygame.K_a, pygame.K_d),
                          pair(pygame.K_UP, pygame.K_DOWN),
                          pair(pygame.K_LEFT, pygame.K_RIGHT)])
        for pad in list(self.pads.values())[:1]:
            if pad.get_numaxes() >= 4:  # Xbox layout: 0, 1 left stick; 2, 3 right stick
                left_x, left_y, right_x, right_y = (self.dead_zone(pad.get_axis(i))
                                                    for i in range(4))
                stick += [-right_y, -right_x, -left_y, -left_x]   # pushing up reads negative
        return np.clip(stick, -1, 1)

    @staticmethod
    def dead_zone(value):
        return 0.0 if abs(value) < DEAD_ZONE else value

    # ---- drawing ---------------------------------------------------------------------------
    def line(self, a, b, colour, width=1):
        pixels = self.camera.segment(np.asarray(a, float), np.asarray(b, float),
                                     self.screen.get_size())
        if pixels is not None and np.abs(pixels).max() < 1e5:
            pygame.draw.line(self.screen, colour, *pixels.tolist(), width)

    def loop(self, points, colour, width=0):
        pixels, depth = self.camera.project(points, self.screen.get_size())
        if depth.min() > 0.1 and np.abs(pixels).max() < 1e5:
            pygame.draw.polygon(self.screen, colour, pixels.tolist(), width)

    @staticmethod
    def ring(radius, n=20):
        angle = np.linspace(0, 2 * np.pi, n, endpoint=False)
        return radius * np.stack([np.cos(angle), np.sin(angle), np.zeros(n)], axis=1)

    def draw_floor(self):
        cx, cy = np.round(self.camera.focus[:2])
        for k in range(-8, 9):
            for a, b, value in (((cx + k, cy - 8, 0), (cx + k, cy + 8, 0), cx + k),
                                ((cx - 8, cy + k, 0), (cx + 8, cy + k, 0), cy + k)):
                self.line(a, b, FLOOR_AXIS if value == 0 else FLOOR_LINE)

    def draw_vehicle(self):
        x, d = self.sim.x, self.sim.nominal.moment_arm_xy * DRAW_SCALE
        centre = x[:3]
        self.loop(self.ring(1.5 * d) + [centre[0], centre[1], 0.0], SHADOW)
        self.line(centre, [centre[0], centre[1], 0.0], FLOOR_LINE)
        R = rotation_matrix(*x[6:9])
        hubs = np.array([[d, -d, 0], [-d, -d, 0], [-d, d, 0], [d, d, 0]])  # rotors.py numbering
        for i, hub in enumerate(hubs):
            tip = centre + R @ hub
            front = i in (0, 3)
            self.line(centre, tip, FRONT if front else BODY, 5)
            self.loop(tip + self.ring(0.75 * d) @ R.T, COLOURS[self.sim.controller_name], 2)

    def draw_target(self):
        target, yaw = self.sim.target.position, self.sim.target.yaw
        self.loop(target + self.ring(0.12), TARGET, 2)
        for axis in np.eye(3):
            self.line(target - 0.05 * axis, target + 0.05 * axis, TARGET, 2)
        self.line(target, target + 0.22 * np.array([math.cos(yaw), math.sin(yaw), 0]), TARGET, 2)
        self.line(target, [target[0], target[1], 0], (44, 92, 62))

    def draw_trail(self):
        points = list(self.trail)
        for a, b in zip(points, points[1:]):
            self.line(a, b, (110, 122, 146), 2)

    def text(self, words, x, y, colour=TEXT, font=None):
        self.screen.blit((font or self.font).render(words, True, colour), (x, y))

    def bar(self, x, y, fraction, colour):
        pygame.draw.rect(self.screen, FLOOR_LINE, (x, y, 110, 9), border_radius=4)
        width = int(110 * min(max(fraction, 0), 1))
        pygame.draw.rect(self.screen, colour, (x, y, width, 9), border_radius=4)

    def draw_readouts(self):
        sim, x = self.sim, self.sim.x
        self.text(sim.controller_name.upper(), 20, 12, COLOURS[sim.controller_name], self.big)
        roll, pitch, yaw = np.degrees(x[6:9])
        yaw = (yaw + 180) % 360 - 180
        lines = [
            f"height {x[2]:.2f} m     speed {np.linalg.norm(x[3:6]):.2f} m/s",
            f"distance to target {np.linalg.norm(sim.target.position - x[:3]):.2f} m",
            f"roll {roll:+.1f}   pitch {pitch:+.1f}   yaw {yaw:+.0f} deg",
        ]
        for i, words in enumerate(lines):
            self.text(words, 20, 56 + 23 * i)
        wind = np.linalg.norm(sim.wind)
        for i, (name, on, words) in enumerate((
                ("wind", sim.wind_name != "calm", f"{sim.wind_name}, {wind:.1f} m/s"),
                ("noise", sim.noisy, "on" if sim.noisy else "off"),
                ("mass", sim.payload, "+20 %" if sim.payload else "normal"))):
            self.text(name, 20, 134 + 23 * i, DIM)
            self.text(words, 75, 134 + 23 * i, TEXT if on else DIM)
        for i, speed in enumerate(x[12:16]):
            fraction = speed / sim.nominal.omega_max
            self.text(f"rotor {i + 1}", 20, 211 + 21 * i, DIM)
            self.bar(85, 220 + 21 * i, fraction, WARN if fraction > 0.97 else (120, 170, 220))

    def draw_help(self):
        width, height = self.screen.get_size()
        if not self.help:
            self.text("H: help", width - 85, height - 34, DIM)
            return
        panel = pygame.Surface((400, 24 * len(HELP) + 24), pygame.SRCALPHA)
        panel.fill((14, 17, 23, 215))
        left, top = width - 415, 15
        self.screen.blit(panel, (left, top))
        for i, (key, words) in enumerate(HELP):
            self.text(key, left + 14, top + 11 + 24 * i, TARGET)
            self.text(words, left + 110, top + 11 + 24 * i)

    def draw(self):
        self.screen.fill(SKY)
        # Look a third of the way from the vehicle to the target, so both stay in view.
        here = self.sim.x[:3]
        self.camera.aim(here + (self.sim.target.position - here) / 3, self.sim.target.yaw)
        self.draw_floor()
        self.draw_trail()
        self.draw_target()
        self.draw_vehicle()
        self.draw_readouts()
        self.draw_help()
        message = (f"Crashed: {self.sim.crash}. Press R to reset." if self.sim.crash
                   else "Paused" if self.paused else None)
        if message:
            image = self.big.render(message, True, WARN if self.sim.crash else TEXT)
            width, height = self.screen.get_size()
            self.screen.blit(image, image.get_rect(center=(width // 2, height - 70)))

    # ---- main loop -------------------------------------------------------------------------
    def tick(self, wall_dt, stick=None):
        """One screen frame. stick overrides the keyboard (used by the tests)."""
        for event in pygame.event.get():
            self.handle(event)
        self.sim.stick = self.read_stick() if stick is None else np.asarray(stick, float)
        if not self.paused:
            self.sim.advance(wall_dt)
            if self.frame % 2 == 0 and not self.sim.crash:
                self.trail.append(self.sim.x[:3].copy())
        self.frame += 1
        self.draw()
        pygame.display.flip()

    def run(self):
        clock = pygame.time.Clock()
        while self.running:
            self.tick(clock.tick(FPS) / 1000)
        pygame.quit()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--controller", choices=("lqr", "pid"), default="lqr")
    parser.add_argument("--seed", type=int, default=0, help="for the noise, gusts and shoves")
    args = parser.parse_args(argv)
    App(LiveSim(args.controller, args.seed)).run()


if __name__ == "__main__":
    main()
