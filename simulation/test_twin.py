# test_twin.py -- tests for agv_config, node_layer, twin, recording (no pygame).
#   python test_twin.py

import itertools
import math
import unittest

from agv_config import DEFAULT as C, Noise, noise_level
import grid_nav
import node_layer
import recording
import sim_core
import twin
from grid_nav import N, E, S, W


def free_twin(node=(0, 0), heading=E, obstacles=(), rows=3, cols=3, **kw):
    return twin.Twin(C, twin.Arena(C, rows, cols, obstacles), node, heading, **kw)


class TestMotorModel(unittest.TestCase):

    def test_fit_goes_through_both_calibration_points(self):
        self.assertAlmostEqual(C.wheel_speed(C.FWD_PWM), C.FWD_SPEED_CM_S, places=6)
        w = 2 * C.wheel_speed(C.TURN_PWM) / C.TRACK_CM
        self.assertAlmostEqual(math.degrees(w), C.TURN_RATE_DEG_S, places=6)
        self.assertAlmostEqual(C.MOTOR_DEAD, C.MIN_RUN_PWM, delta=2.0)   # fit agrees with MIN_RUN_PWM

    def test_forward_speed_18_cm_s(self):
        t = free_twin()
        t.drive(C.FWD_PWM, C.FWD_PWM)
        t.wait_ms(500)
        x0 = t.x
        t.wait_ms(1000)
        self.assertAlmostEqual(t.x - x0, 18.0, delta=0.2)
        # R duty is rounded to an integer (110 * 1.05 -> 116), like the firmware,
        # so "balanced" still leaves a small drift: about 0.35 cm over 27 cm
        self.assertAlmostEqual(t.y, 0.0, delta=0.5)

    def test_spin_rate_225_deg_s(self):
        t = free_twin()
        t.drive(C.TURN_PWM, -C.TURN_PWM)                      # right turn = clockwise
        t.wait_ms(500)
        th0 = t.th
        t.wait_ms(1000)
        self.assertAlmostEqual(math.degrees(t.th - th0), 225.0, delta=3.0)
        self.assertAlmostEqual(math.hypot(t.x, t.y), 0.0, delta=0.3)   # spins about the axle

    def test_deadband_and_cap(self):
        t = free_twin()
        t.drive(10, -10)
        self.assertEqual((t.duty_l, t.duty_r), (70, -74))     # _shape + R_SCALE
        t.drive(999, 999)
        self.assertEqual((t.duty_l, t.duty_r), (200, 200))    # MAX_PWM


class TestSensors(unittest.TestCase):

    def test_bar_geometry(self):
        t = free_twin(heading=E)
        pts = t.ir_points()
        self.assertAlmostEqual(pts[2][0], 6.35)
        self.assertAlmostEqual(pts[4][1] - pts[0][1], 8.88, places=2)   # outer to outer
        self.assertLess(pts[0][1], 0)                         # sensor 0 = robot's LEFT (north when facing E)

    def test_centred_on_5cm_tape_reads_three_sensors(self):
        # the reason JUNCTION_MIN_SENSORS is 4: pitch 2.22 cm < half tape 2.5 cm
        t = free_twin((0, 0), E)
        t.x = 15.0
        self.assertEqual(t.read_ir(), [False, True, True, True, False])

    def test_junction_patterns(self):
        t = free_twin((1, 0), E)
        t.x = 30 - 6.35                                       # bar over the centre cross
        self.assertEqual(sum(t.read_ir()), 5)
        t = free_twin((0, 0), E)
        t.x = 30 - 6.35                                       # bar over a T on the edge
        self.assertEqual(t.read_ir(), [False, True, True, True, True])

    def test_sonar_ranges(self):
        t = free_twin((0, 0), E, obstacles={(0, 1)})
        self.assertAlmostEqual(t.ping_cm(), 30 - 4 - 6.35, places=2)   # 19.65 cm
        t = free_twin((0, 0), E, obstacles={(0, 2)})
        self.assertAlmostEqual(t.ping_cm(), 60 - 4 - 6.35, places=2)   # > 27: next node is free
        t = free_twin((0, 0), E, obstacles={(1, 1), (1, 0)})
        self.assertEqual(t.ping_cm(), 999.0)                  # neighbours are outside the cone

    def test_line_error_matches_v33(self):
        le = node_layer.line_error
        self.assertEqual(le([0, 0, 0, 0, 0], C.SENSOR_WEIGHTS), (0, 0.0))
        self.assertEqual(le([0, 0, 1, 1, 0], C.SENSOR_WEIGHTS), (2, 0.5))
        self.assertEqual(le([1, 1, 0, 0, 0], C.SENSOR_WEIGHTS), (2, -1.5))


class TestNodeLayer(unittest.TestCase):

    def _layer(self, node, heading, **kw):
        t = free_twin(node, heading, **kw)
        return t, node_layer.NodeLayer(t, C, node, heading)

    def test_forward_puts_axle_on_next_node(self):
        for h, target in ((E, (0, 1)), (S, (1, 0))):
            t, lay = self._layer((0, 0), h)
            lay.do('F')
            self.assertEqual(lay.node, target)
            nx, ny = t.arena.node_xy(target)
            self.assertLess(math.hypot(t.x - nx, t.y - ny), 1.0)      # < 1 cm stop error
            self.assertEqual((t.duty_l, t.duty_r), (0, 0))

    def test_turns_reacquire_the_line(self):
        for cmd, want in (('L', 0.0), ('R', 180.0), ('U', 270.0)):
            t, lay = self._layer((1, 1), S)                           # facing S = 90 deg
            lay.do(cmd)
            err = (math.degrees(t.th) - want + 180) % 360 - 180
            self.assertLess(abs(err), 6.0, cmd)
            self.assertLess(math.hypot(t.x - 30, t.y - 30), 0.5)      # turned in place

    def test_blocked_ahead(self):
        t, lay = self._layer((0, 0), E, obstacles={(0, 1)})
        self.assertTrue(lay.blocked_ahead())
        self.assertEqual(lay.pings, C.SONAR_SAMPLES)
        t, lay = self._layer((0, 0), S, obstacles={(0, 1)})
        self.assertFalse(lay.blocked_ahead())

    def test_no_line_raises_fault(self):
        t, lay = self._layer((0, 0), N)                               # facing off the grid
        with self.assertRaises(node_layer.NodeFault):
            lay.do('F')


class TestMissions(unittest.TestCase):

    def test_all_256_layouts_match_the_grid_simulator(self):
        # without noise the twin must make EXACTLY the decisions of sim_core.World
        nodes = [(r, c) for r in range(3) for c in range(3) if (r, c) != (0, 0)]
        n = 0
        for k in range(len(nodes) + 1):
            for obs in itertools.combinations(nodes, k):
                obs = set(obs)
                ref = sim_core.World(obs, (0, 0), S, (2, 2)).run()
                rec = twin.run_mission(obs, (0, 0), S, (2, 2), record=False)
                self.assertTrue(rec.success, obs)
                self.assertEqual(rec.commands, ref.log, obs)
                self.assertEqual(rec.belief, ref.learned, obs)
                self.assertEqual(rec.outcome, ref.status, obs)
                n += 1
        self.assertEqual(n, 256)

    def test_bigger_grid(self):
        rec = twin.run_mission({(1, 1), (2, 3), (0, 4)}, (0, 0), E, None, rows=4, cols=6)
        self.assertEqual((rec.outcome, rec.goal), ("ARRIVED", (3, 5)))
        self.assertEqual((grid_nav.ROWS, grid_nav.COLS), (3, 3))      # restored afterwards

    def test_recording_does_not_change_the_run(self):
        for seed in range(6):
            a = twin.run_mission({(1, 1)}, noise=noise_level(3), seed=seed, record=True)
            b = twin.run_mission({(1, 1)}, noise=noise_level(3), seed=seed, record=False)
            self.assertEqual((a.outcome, a.commands, a.final_xy), (b.outcome, b.commands, b.final_xy))

    def test_recording_contents(self):
        rec = twin.run_mission({(1, 1), (2, 1)})
        self.assertEqual(rec.outcome, "ARRIVED")
        self.assertEqual(len(rec.frames), round(rec.frames[-1].t / 0.01) + 1)   # one frame per 10 ms
        last = len(rec.frames) - 1
        self.assertEqual(rec.belief_at(0), set())
        self.assertEqual(rec.belief_at(last), {(1, 1), (2, 1)})
        st = rec.stats_at(last)
        self.assertEqual(st["cmds"], rec.commands)
        self.assertEqual(st["sonar"], st["moves"] + st["learned"])
        self.assertTrue(all(len(f.bits) == 5 for f in rec.frames))

    def test_failure_injection_outcomes(self):
        # sonar never hears the box -> drives into it
        r = twin.run_mission({(1, 0)}, (0, 0), S, (2, 0), noise=Noise(sonar_miss=1.0))
        self.assertEqual((r.outcome, r.success), ("CRASH", False))
        # sonar always sees a phantom -> gives up although the grid is empty
        r = twin.run_mission(set(), noise=Noise(sonar_false_pos=1.0))
        self.assertEqual((r.outcome, r.success), ("FALSE_NO_PATH", False))
        # blocked goal is still a SUCCESS when it is reported correctly
        r = twin.run_mission({(2, 2)})
        self.assertEqual((r.outcome, r.success), ("NO_PATH", True))

    def test_junction_rule_three_sensors_fails(self):
        r = twin.run_mission(set(), cfg=C.with_(JUNCTION_MIN_SENSORS=3))
        self.assertFalse(r.success)


class TestGridRecording(unittest.TestCase):

    def test_matches_world(self):
        obs = {(1, 1), (2, 1)}
        ref = sim_core.World(obs, (0, 0), S, (2, 2)).run()
        rec = recording.grid_recording(3, 3, obs, (0, 0), S, (2, 2))
        self.assertEqual(rec.commands, ref.log)
        self.assertEqual(rec.belief_at(len(rec.frames) - 1), ref.learned)
        self.assertEqual(rec.outcome, "ARRIVED")
        f = rec.frames[-1]
        self.assertAlmostEqual(f.x, 60.0)
        self.assertAlmostEqual(f.y, 60.0)
        self.assertAlmostEqual(f.odo, 30.0 * ref.moves)


if __name__ == "__main__":
    unittest.main()
