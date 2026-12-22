# fake_board.py -- a pretend ESP32 robot, to run board/cal.py on a PC.
# Everything it produces is MADE UP. Its physics is written separately from
# twin.py (first-order motor lag, point sensors, a cone-shaped sonar) so that a
# recovery test is not the fit checking itself.

import builtins
import importlib.util
import math
import os
import random
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
ROOT = os.path.dirname(SIM)

TRIG, ECHO, BOOT = 21, 19, 0
IR_PINS = (34, 32, 33, 25, 27)
AHEAD = 6.35                      # IR bar and sonar ahead of the axle, cm


class Idle(Exception):
    """The program waits for a button press that will never come."""


class World:
    def __init__(self, truth, seed=0):
        self.truth = truth
        self.rng = random.Random(seed)
        self.us = 0
        self.x = self.y = self.th = 0.0
        self.vl = self.vr = 0.0
        self.pins = {}
        self.duty = {13: 0, 15: 0}
        self.tape = []                # rectangles (x0, y0, x1, y1)
        self.box = None               # rectangle
        self.presses = []             # (start_us, end_us)
        self.answers = []             # (callable to set the scene, typed text)
        self.distance_driven = 0.0
        self.spin_gain = 1.0          # redrawn at the start of every spin
        self._spinning = False

    # ------------------------------------------------------------ scenes
    def put(self, x=0.0, y=0.0, th=0.0):
        self.x, self.y, self.th = x, y, th
        self.vl = self.vr = 0.0

    def ladder_floor(self, stripes):
        """stripes: (near, far) measured from the point under the middle sensor."""
        inset = (self.truth["tape_cm"] - self.truth["tape_seen_cm"]) / 2.0
        self.tape = [(AHEAD + a + inset, -15.0, AHEAD + b - inset, 15.0) for a, b in stripes]
        self.put()

    def tape_line(self, centre_y):
        """One tape along x (the robot slides across it)."""
        h = self.truth["tape_seen_cm"] / 2.0
        self.tape = [(-50.0, centre_y - h, 50.0, centre_y + h)]

    def grid(self, side=3, spacing=30.0):
        h = self.truth["tape_seen_cm"] / 2.0
        end = (side - 1) * spacing
        self.tape = []
        for k in range(side):
            self.tape.append((-h, k * spacing - h, end + h, k * spacing + h))
            self.tape.append((k * spacing - h, -h, k * spacing + h, end + h))

    def on_tape(self, x, y):
        return any(a <= x <= c and b <= y <= d for a, b, c, d in self.tape)

    def press(self, ms, after_ms=100):
        base = max(self.us, self.presses[-1][1] if self.presses else 0)
        start = base + after_ms * 1000
        self.presses.append((start, start + ms * 1000))

    def motors_on(self):
        return bool(self.duty[13] or self.duty[15])

    # ------------------------------------------------------------ physics
    def _speed(self, pwm_pin, a_pin, b_pin, scale, gain):
        d = self.duty[pwm_pin]
        a, b = self.pins.get(a_pin, 0), self.pins.get(b_pin, 0)
        if not d or a == b:
            return 0.0
        v = curve(self.truth["speed"], d / 257.0 / scale) * gain
        return v if a else -v

    def advance(self, us):
        imb = self.truth["imbalance"]
        tau = self.truth["tau_s"]
        tl = self._speed(13, 12, 14, 1.00, 1.0 - imb / 2)
        tr = self._speed(15, 4, 2, 1.05, 1.0 + imb / 2)
        spinning = tl * tr < 0
        if spinning and not self._spinning:
            self.spin_gain = 1.0 + self.rng.gauss(0.0, self.truth.get("turn_error", 0.0))
        self._spinning = spinning
        if spinning:
            tl, tr = tl * self.spin_gain, tr * self.spin_gain
        while us > 0:
            step = min(us, 500)
            dt = step / 1e6
            k = 1.0 - math.exp(-dt / tau)
            self.vl += (tl - self.vl) * k
            self.vr += (tr - self.vr) * k
            v = (self.vl + self.vr) / 2.0
            self.th += (self.vl - self.vr) / self.truth["track_cm"] * dt
            self.x += v * math.cos(self.th) * dt
            self.y += v * math.sin(self.th) * dt
            self.distance_driven += abs(v) * dt
            self.us += step
            us -= step

    def ir(self, i):
        fx, fy = math.cos(self.th), math.sin(self.th)
        off = (i - 2) * self.truth["ir_pitch_cm"]
        return self.on_tape(self.x + AHEAD * fx - off * fy, self.y + AHEAD * fy + off * fx)

    def echo_cm(self):
        t, rng = self.truth, self.rng
        best = None
        if self.box is not None:
            ox = self.x + AHEAD * math.cos(self.th)
            oy = self.y + AHEAD * math.sin(self.th)
            x0, y0, x1, y1 = self.box
            half = math.radians(t["sonar_half_deg"])
            for i in range(121):              # points on the box outline
                f = i / 120.0
                for px, py in ((x0, y0 + f * (y1 - y0)), (x0 + f * (x1 - x0), y0),
                               (x0 + f * (x1 - x0), y1)):
                    ang = math.atan2(py - oy, px - ox) - self.th
                    ang = math.atan2(math.sin(ang), math.cos(ang))
                    if abs(ang) <= half:
                        d = math.hypot(px - ox, py - oy)
                        best = d if best is None else min(best, d)
        if rng.random() < t["sonar_false_pos"]:
            return rng.uniform(6.0, 25.0)
        if best is None or rng.random() < t["sonar_miss"]:
            return None
        return best + t["sonar_bias_cm"] + rng.gauss(0.0, t["sonar_sigma_cm"])

    # ------------------------------------------------------------ fake modules
    def _modules(self):
        world = self

        class Pin:
            IN, OUT, PULL_UP = 0, 1, 2

            def __init__(self, n, mode=0, pull=None, value=None):
                self.n = n
                if value is not None:
                    world.pins[n] = value

            def value(self, v=None):
                if v is not None:
                    world.pins[self.n] = v
                    return None
                if self.n in IR_PINS:
                    world.advance(20)
                    on = world.ir(IR_PINS.index(self.n))
                    if world.rng.random() < world.truth.get("ir_flip", 0.0):
                        on = not on
                    return 0 if on else 1
                if self.n == BOOT:
                    world.advance(5)
                    return 0 if any(a <= world.us < b for a, b in world.presses) else 1
                return world.pins.get(self.n, 0)

        class PWM:
            def __init__(self, pin, freq=0, duty_u16=0):
                self.n = pin.n
                world.duty[self.n] = duty_u16

            def duty_u16(self, v):
                world.duty[self.n] = v

        def time_pulse_us(pin, level, timeout):
            d = world.echo_cm()
            us = None if d is None else d * 2.0 / 0.0343
            if us is None or us > timeout:
                world.advance(timeout)
                return -1
            world.advance(int(us) + 200)
            return int(us)

        machine = types.ModuleType("machine")
        machine.Pin, machine.PWM, machine.time_pulse_us = Pin, PWM, time_pulse_us

        def sleep_us(us):
            pending = [b for a, b in world.presses if b > world.us]
            if us >= 20000 and not world.motors_on() and world.waiting and not pending:
                raise Idle()
            world.advance(int(us))

        t = types.ModuleType("time")
        t.sleep_us = sleep_us
        t.sleep_ms = lambda ms: sleep_us(ms * 1000)
        t.ticks_us = lambda: world.us
        t.ticks_ms = lambda: world.us // 1000
        t.ticks_diff = lambda a, b: a - b
        t.ticks_add = lambda a, b: a + b
        gc = types.ModuleType("gc")
        gc.collect = lambda: None
        return {"machine": machine, "time": t, "gc": gc}

    def load_cal(self, folder):
        """Import a fresh copy of the board programs, wired to this world."""
        fakes = self._modules()
        files = {"grid_nav": os.path.join(ROOT, "grid_nav.py"),
                 "node_layer": os.path.join(SIM, "node_layer.py"),
                 "robot_main": os.path.join(SIM, "robot_main.py"),
                 "cal": os.path.join(HERE, "board", "cal.py")}
        saved = {n: sys.modules.get(n) for n in list(fakes) + list(files)}
        sys.modules.update(fakes)
        try:
            for name, path in files.items():
                spec = importlib.util.spec_from_file_location(name, path)
                mod = importlib.util.module_from_spec(spec)
                sys.modules[name] = mod
                spec.loader.exec_module(mod)
            cal = sys.modules["cal"]
        finally:
            for name, old in saved.items():
                if old is None:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = old
        cal.LOG = os.path.join(folder, "cal_log.csv")
        cal.NEXT = os.path.join(folder, "cal_next.txt")
        cal.print = lambda *a, **k: None

        def ask(prompt=""):
            if not world_self.answers:
                return "q"
            scene, text = world_self.answers.pop(0)
            scene()
            return text

        world_self = self
        cal.input = ask
        inner = cal._wait_press

        def wait_press(button):
            self.waiting = True
            try:
                return inner(button)
            finally:
                self.waiting = False

        cal._wait_press = wait_press
        return cal

    waiting = False


def curve(points, pwm):
    """Piecewise-linear speed curve through (pwm, cm/s) points."""
    if pwm <= points[0][0]:
        return points[0][1]
    for (p0, v0), (p1, v1) in zip(points, points[1:]):
        if pwm <= p1:
            return v0 + (v1 - v0) * (pwm - p0) / (p1 - p0)
    return points[-1][1]
