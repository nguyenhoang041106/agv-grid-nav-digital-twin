# test_robot_main.py -- PC test of robot_main.py WITHOUT the robot.
#
# A fake `machine` module is wired to the digital twin (twin.py): the IR pins
# read the twin's sensors, the motor pins/PWM drive the twin's wheels,
# time_pulse_us returns the twin's sonar echo, and sleep_ms advances the twin's
# physics. So the REAL robot_main.py code (pins, drive(), ping_cm(), the
# mission) drives the simulated robot exactly as it will drive the ESP32.
#
# robot_main.py is in this folder too, grid_nav.py one folder up. Run:
#   python simulation/test_robot_main.py

import io
import itertools
import os
import sys
import time
import types
import unittest
from contextlib import redirect_stdout

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (HERE, os.path.dirname(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

import agv_config
import grid_nav
import sim_core
import twin
from agv_config import noise_level

# ---------------------------------------------------------------- fake board
class Board:
    """Connects fake pins to one Twin."""
    current = None

    def __init__(self, tw, cfg):
        self.tw, self.cfg = tw, cfg
        self.pins = {}
        self.duty = {}
        self.ir_cache = None

    def sync_motors(self):
        c = self.cfg

        def signed(in1, in2, pwm):
            d = self.duty.get(pwm, 0) // 257
            a, b = self.pins.get(in1, 0), self.pins.get(in2, 0)
            return d if (a, b) == (1, 0) else (-d if (a, b) == (0, 1) else 0)

        l = signed(c.AIN1_PIN, c.AIN2_PIN, c.PWMA_PIN)
        r = signed(c.BIN1_PIN, c.BIN2_PIN, c.PWMB_PIN)
        t = self.tw
        spinning = l * r < 0                       # same spin-noise rule as Twin.drive
        if spinning and not t._spinning:
            e = t.noise.turn_error
            t.spin_gain = 1.0 + (t.rng.gauss(0.0, e) if e else 0.0)
        t._spinning = spinning
        t.duty_l, t.duty_r = l, r                  # already scaled + capped by robot_main


class FakePin:
    OUT, IN = 1, 0

    def __init__(self, n, mode=None, value=None):
        self.n = n
        b = Board.current
        if value is not None:
            b.pins[n] = value

    def value(self, v=None):
        b = Board.current
        if v is not None:
            b.pins[self.n] = v
            return None
        sp = b.cfg.SENSOR_PINS
        if self.n in sp:
            if self.n == sp[0] or b.ir_cache is None:   # first sensor read: sample all 5
                b.ir_cache = b.tw.read_ir()
            return 0 if b.ir_cache[sp.index(self.n)] else 1   # LOW = on tape
        return b.pins.get(self.n, 0)


class FakePWM:
    def __init__(self, pin, freq=None, duty_u16=0):
        self.n = pin.n
        Board.current.duty[self.n] = duty_u16

    def duty_u16(self, v):
        Board.current.duty[self.n] = v


def fake_time_pulse_us(pin, level, timeout):
    d = Board.current.tw.ping_cm()
    if d >= 999.0:
        return -1
    us = int(d * 2.0 / 0.0343)
    return us if us <= timeout else -1


machine = types.ModuleType("machine")
machine.Pin, machine.PWM, machine.time_pulse_us = FakePin, FakePWM, fake_time_pulse_us
sys.modules["machine"] = machine

# MicroPython time functions on top of CPython's time module, driven by the twin clock
time.ticks_ms = lambda: Board.current.tw.t_ms
time.ticks_diff = lambda a, b: a - b
time.ticks_add = lambda a, b: a + b
time.sleep_us = lambda us: None


def _sleep_ms(ms):
    b = Board.current
    b.sync_motors()
    b.tw.wait_ms(ms)


time.sleep_ms = _sleep_ms

import robot_main  # noqa: E402  (after the fakes)
import node_layer


class StallingLog:
    """Stands in for run_log.txt on the ESP32's flash: writing the one line that
    contains `text` blocks the program for `ms` (the robot is standing still)."""

    def __init__(self, text, ms):
        self.text, self.ms, self.stalls = text, ms, 0

    def write(self, line):
        if self.text in line:
            self.stalls += 1
            time.sleep_ms(self.ms)

    def close(self):
        pass


def run(obstacles, start=(0, 0), heading=grid_nav.S, goal=(2, 2), noise=None, seed=0, telemetry=False,
        log_file=None):
    """robot_main.run_mission on a twin. -> (status, commands, twin, printed text)."""
    cfg = robot_main.Config()
    # the twin has no model for the real robot's extra ~4 cm of travel, so in simulation the robot
    # code runs with the twin's creep value (the real-floor value is checked in the config test)
    cfg.NODE_CREEP_CM = agv_config.DEFAULT.NODE_CREEP_CM
    tw = twin.Twin(agv_config.DEFAULT, twin.Arena(agv_config.DEFAULT, 3, 3, obstacles),
                   start, heading, noise, seed)
    Board.current = Board(tw, cfg)
    hal = robot_main.HAL(cfg)
    robot_main.TELEMETRY = telemetry or log_file is not None
    robot_main.LOG_FILE = None          # no file writes on the PC
    if log_file is not None:            # ... except into the stand-in object
        robot_main.LOG_FILE = "run_log.txt"
        robot_main.open = lambda *a, **k: log_file
    out = io.StringIO()
    try:
        with redirect_stdout(out):
            st, node, hd, cmds = robot_main.run_mission(hal, cfg, start, heading, goal)
    except twin.TwinCrash:
        return "CRASH", None, tw, out.getvalue()
    finally:
        robot_main.__dict__.pop("open", None)
    return st, cmds, tw, out.getvalue()


class TestRobotMain(unittest.TestCase):

    def test_config_matches_pc_config(self):
        # every value node_layer uses must be the same on the robot and in the twin
        c, d = robot_main.Config(), agv_config.DEFAULT
        # NODE_CREEP_CM is the one deliberate exception: the robot uses the value measured on the
        # real floor (NODE_CREEP_REAL_CM), the twin keeps its own (see agv_config.py)
        names = [k for k in vars(robot_main.Config) if k.isupper() and hasattr(d, k) and k != "NODE_CREEP_CM"]
        self.assertGreater(len(names), 30)
        for k in names:
            self.assertEqual(getattr(c, k), getattr(d, k), k)
        self.assertEqual(c.NODE_CREEP_CM, d.NODE_CREEP_REAL_CM)

    def test_fault_class_can_be_raised_under_micropython(self):
        # MicroPython has no Exception.__init__, so calling it by name turns a fault into
        # AttributeError. CPython accepts it, so only the source can be checked here.
        for f in (node_layer.__file__, robot_main.__file__, grid_nav.__file__):
            with open(f, encoding="utf-8") as fh:
                self.assertNotIn("Exception.__init__(", fh.read(), f)
        fault = node_layer.NodeFault("HOP_TIMEOUT")
        self.assertEqual((fault.kind, str(fault)), ("HOP_TIMEOUT", "HOP_TIMEOUT"))

    def test_all_256_layouts_like_the_grid_simulator(self):
        nodes = [(r, c) for r in range(3) for c in range(3) if (r, c) != (0, 0)]
        n = 0
        for k in range(len(nodes) + 1):
            for obs in itertools.combinations(nodes, k):
                obs = set(obs)
                ref = sim_core.World(obs, (0, 0), grid_nav.S, (2, 2)).run()
                st, cmds, tw, _ = run(obs)
                self.assertEqual(st, ref.status, obs)
                self.assertEqual(cmds, ref.log, obs)
                if st == grid_nav.ARRIVED:
                    self.assertTrue(tw.at_node((2, 2)), (obs, tw.x, tw.y))
                n += 1
        self.assertEqual(n, 256)

    def test_every_start_heading_and_goal_on_empty_grid(self):
        for start in [(r, c) for r in range(3) for c in range(3)]:
            for goal in [(r, c) for r in range(3) for c in range(3)]:
                for h in range(4):
                    st, cmds, tw, _ = run(set(), start, h, goal)
                    if start == goal:
                        self.assertEqual(st, grid_nav.ARRIVED)
                        continue
                    if st != grid_nav.ARRIVED:
                        # facing off the grid at an edge is fine (it turns first); anything else is a bug
                        self.fail((start, h, goal, st))
                    self.assertTrue(tw.at_node(goal), (start, h, goal))

    def test_with_assumed_noise(self):
        ok = 0
        N = 300
        import random
        for seed in range(N):
            rng = random.Random(seed)
            cells = [(r, c) for r in range(3) for c in range(3) if (r, c) != (0, 0)]
            obs = set(rng.sample(cells, seed % 4))
            ref = sim_core.World(obs, (0, 0), grid_nav.S, (2, 2)).run()
            st, cmds, tw, _ = run(obs, noise=noise_level(1), seed=seed)
            good = st == ref.status and (st != grid_nav.ARRIVED or tw.at_node((2, 2)))
            ok += good
        print("\n  noise level 1: %d / %d missions correct (%.1f %%)" % (ok, N, 100.0 * ok / N))
        self.assertGreaterEqual(ok / N, 0.97)

    def test_telemetry_lines(self):
        st, cmds, tw, text = run({(1, 0)}, telemetry=True)
        lines = [l for l in text.splitlines() if l.startswith("@AGV")]
        self.assertTrue(lines[0].split()[2] == "START" and lines[-1].split()[2] == "DONE")
        self.assertIn("SONAR 1,0 1", text)                    # the box was seen
        self.assertEqual(sum(1 for l in lines if l.split()[2] == "CMD"), len(cmds))
        print("\n  example telemetry:\n    " + "\n    ".join(lines[:6]) + "\n    ...\n    " + lines[-1])

    def _hal(self):
        cfg = robot_main.Config()
        tw = twin.Twin(agv_config.DEFAULT, twin.Arena(agv_config.DEFAULT, 3, 3), (0, 0), grid_nav.S)
        Board.current = Board(tw, cfg)
        return robot_main.HAL(cfg), tw

    def test_timed_wait_lasts_its_full_time_after_a_pause(self):
        # creep, blind turn and sonar gap are durations: time spent BEFORE the call
        # (logging, planning) must not be taken off them
        hal, tw = self._hal()
        hal.wait_ms(10)
        tw.wait_ms(120)                              # the program is busy elsewhere
        t0 = tw.t_ms
        hal.wait_ms(300)
        self.assertEqual(tw.t_ms - t0, 300)

    def test_control_loop_tick_still_absorbs_its_own_work(self):
        # the 10 ms loop is scheduled: 3 ms of work in the body means 7 ms of sleep
        real = time.ticks_ms, time.sleep_ms
        clock, slept = [1000], []

        def sleep(ms):
            slept.append(ms)
            clock[0] += ms

        self._hal()
        time.ticks_ms, time.sleep_ms = (lambda: clock[0]), sleep
        try:
            hal = robot_main.HAL(robot_main.Config())
            for _ in range(3):
                clock[0] += 3
                hal.wait_ms(10)
        finally:
            time.ticks_ms, time.sleep_ms = real
        self.assertEqual(slept, [7, 7, 7])

    def test_flash_stall_before_a_turn_does_not_shorten_it(self):
        # 127 ms is the extra gap seen after one telemetry line in the real M2 logs.
        # Here it hits the line that reports the box, right before the robot turns away.
        flash = StallingLog("SONAR 1,1 1", 127)
        st, cmds, tw, _ = run({(1, 1), (2, 1)}, log_file=flash)
        self.assertEqual(flash.stalls, 1)
        self.assertEqual(st, grid_nav.ARRIVED, cmds)
        self.assertTrue(tw.at_node((2, 2)), (tw.x, tw.y))


if __name__ == "__main__":
    unittest.main(verbosity=2)
