# test_calibration.py -- tests for the calibration kit. All data here is MADE UP:
# the board programs run on a fake ESP32 (fake_board.py) with known "true" values.
#
#   python simulation/calibration/test_calibration.py

import json
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fake_board
import make_synthetic
import fit_calibration as fit
import calibrated


class TestBoardProgram(unittest.TestCase):
    """Safety behaviour of board/cal.py on the fake ESP32."""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.dir)
        self.world = fake_board.World(make_synthetic.TRUTH, seed=1)
        self.cal = self.world.load_cal(self.dir)
        self.world.ladder_floor(make_synthetic.STRIPES)

    def lines(self):
        path = os.path.join(self.dir, "cal_log.csv")
        if not os.path.exists(path):
            return []
        with open(path) as f:
            return f.read().split("\n")[:-1]

    def test_motors_never_move_without_a_button_press(self):
        self.cal.arm("ladder")
        with self.assertRaises(fake_board.Idle):
            self.cal.main()                       # waits for BOOT for ever
        self.assertEqual(self.world.distance_driven, 0.0)

    def test_arming_records_the_settings_the_robot_is_running(self):
        self.cal.arm("ladder")
        cfg = [ln for ln in self.lines() if ln.startswith("cfg,")]
        self.assertEqual(len(cfg), 1)
        self.assertIn("R_SCALE=1.05", cfg[0])
        self.assertIn("NODE_CREEP_CM=5.5", cfg[0])

    def test_an_unexpected_error_in_the_square_stops_the_robot_and_is_logged(self):
        class Broken:
            def __init__(self, hal, *args):
                self.hal = hal

            def do(self, cmd):
                self.hal.drive(120, 120)
                raise AttributeError("fault class broke")     # what MicroPython does to NodeFault
        self.cal.NodeLayer = Broken
        self.cal.arm("square")
        self.cal.run_one(self.cal._hal(), self.cal._button(), "square", 0)
        self.assertFalse(self.world.motors_on())
        sq = [ln for ln in self.lines() if ln.startswith("sq,")]
        self.assertIn(",ERROR AttributeError,", sq[0])

    def test_a_flicker_on_the_very_first_reading_does_not_spoil_the_run(self):
        real, flipped = self.world.ir, []

        def ir(i):
            on = real(i)
            if i == 2 and not flipped:
                flipped.append(1)
                return not on
            return on
        self.cal.arm("ladder")
        self.world.ir = ir
        self.cal.run_one(self.cal._hal(), self.cal._button(), "ladder", 1)
        run = fit.parse_log("\n".join(self.lines()))[-1]
        times = fit.stripe_times(run)
        self.assertEqual([on for _, on in times], [True, False] * 5)

    def test_one_short_press_runs_exactly_one_run(self):
        self.cal.arm("ladder")
        self.world.press(200)
        with self.assertRaises(fake_board.Idle):
            self.cal.main()
        runs = [ln for ln in self.lines() if ln.startswith("run,")]
        self.assertEqual(len(runs), 1)
        self.assertEqual(runs[0].split(",")[1], "L1")
        self.assertFalse(self.world.motors_on())

    def test_long_press_repeats_the_previous_run_and_discards_it(self):
        self.cal.arm("ladder")
        self.world.press(200)
        self.world.press(2000, after_ms=20000)
        with self.assertRaises(fake_board.Idle):
            self.cal.main()
        kinds = [ln.split(",")[0:2] for ln in self.lines() if not ln.startswith("cfg,")]
        self.assertEqual(kinds, [["run", "L1"], ["discard", "L1"], ["run", "L1"]])

    def test_press_during_a_run_stops_the_motors_and_discards(self):
        self.cal.arm("ladder")
        self.world.press(200)
        self.world.press(200, after_ms=2500)      # 0.5 s into the run (2 s countdown)
        with self.assertRaises(fake_board.Idle):
            self.cal.main()
        self.assertFalse(self.world.motors_on())
        self.assertLess(self.world.distance_driven, 10.0)
        self.assertIn("discard,L1", self.lines())

    def test_progress_survives_a_reset(self):
        self.cal.arm("ladder")
        self.world.press(200)
        with self.assertRaises(fake_board.Idle):
            self.cal.main()
        self.world.press(200)
        with self.assertRaises(fake_board.Idle):
            self.cal.main()                       # as after pressing EN
        ids = [ln.split(",")[1] for ln in self.lines() if ln.startswith("run,")]
        self.assertEqual(ids, ["L1", "L2"])

    def test_press_during_the_square_stops_the_motors(self):
        self.world.grid()
        self.cal.arm("square")
        self.world.press(200)
        self.world.press(500, after_ms=3000)
        with self.assertRaises(fake_board.Idle):
            self.cal.main()
        self.assertFalse(self.world.motors_on())
        self.assertLess(self.world.distance_driven, 40.0)
        sq = [ln for ln in self.lines() if ln.startswith("sq,")]
        self.assertIn(",STOPPED,", sq[0])

    def test_every_sequence_keeps_fit_and_check_apart(self):
        for name in ("ladder", "spin", "timed"):
            sets = {step[0] for step in self.cal.SEQUENCES[name]}
            self.assertEqual(sets, {"fit", "check"}, name)
        fit_pwm = {s[1] for s in self.cal.SEQUENCES["ladder"] if s[0] == "fit"}
        check_pwm = {s[1] for s in self.cal.SEQUENCES["ladder"] if s[0] == "check"}
        self.assertFalse(fit_pwm & check_pwm)


class TestRecovery(unittest.TestCase):
    """A whole made-up session: the fit must find the values that made it."""

    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.mkdtemp()
        make_synthetic.make_session(cls.dir, seed=3)
        cls.data = fit.load(cls.dir)
        cls.result = fit.fit_all(cls.data)
        cls.p = cls.result["params"]
        cls.truth = make_synthetic.TRUTH

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.dir)

    def test_data_is_marked_synthetic_everywhere(self):
        with open(os.path.join(self.dir, "cal_log.csv")) as f:
            self.assertTrue(f.readline().startswith("# SYNTHETIC"))
        self.assertTrue(self.data.synthetic)
        self.assertTrue(self.result["synthetic"])
        md = fit.report_md(self.result)
        self.assertIn("MADE-UP DATA", md.split("\n")[0] + md.split("\n")[2])

    def test_tape_width_and_sensor_pitch(self):
        self.assertAlmostEqual(self.p["TAPE_W_CM"], self.truth["tape_seen_cm"], delta=0.15)
        self.assertAlmostEqual(self.p["IR_PITCH_CM"], self.truth["ir_pitch_cm"], delta=0.06)

    def test_sonar_half_angle(self):
        self.assertAlmostEqual(self.p["SONAR_HALF_ANGLE_DEG"], self.truth["sonar_half_deg"], delta=2.5)

    def test_motor_lag(self):
        self.assertAlmostEqual(self.p["MOTOR_TAU_S"], self.truth["tau_s"], delta=0.015)

    def test_wheel_speed_table(self):
        table = dict(self.p["MOTOR_TABLE"])
        for pwm in (90, 120, 150, 190):
            true = make_synthetic.true_speed(self.truth, pwm)
            self.assertAlmostEqual(table[pwm], true, delta=0.02 * true, msg=pwm)

    def test_effective_track(self):
        self.assertAlmostEqual(self.p["TRACK_CM"], self.truth["track_cm"], delta=0.3)

    def test_noise_values(self):
        n = self.result["noise"]
        self.assertAlmostEqual(n["sonar_sigma_cm"], self.truth["sonar_sigma_cm"], delta=0.12)
        self.assertAlmostEqual(n["sonar_miss"], self.truth["sonar_miss"], delta=0.03)
        self.assertAlmostEqual(n["sonar_false_pos"], self.truth["sonar_false_pos"], delta=0.03)
        self.assertAlmostEqual(n["wheel_imbalance"], abs(self.truth["imbalance"]), delta=0.004)
        self.assertAlmostEqual(n["turn_error"], self.truth["turn_error"], delta=0.012)
        self.assertAlmostEqual(n["ir_flip"], self.truth["ir_flip"], delta=0.0004)

    def test_calibrated_twin_beats_default_on_the_check_runs(self):
        checks = {c["name"]: c for c in self.result["checks"]}
        for name in ("IR sensor readings wrong", "sonar hit / no hit wrong",
                     "stripe edge time error", "spin rate error", "distance error",
                     "square: hop time error"):
            self.assertIn(name, checks)
            self.assertLess(checks[name]["calibrated"], checks[name]["default"], name)

    def test_check_runs_never_change_a_fitted_value(self):
        data = fit.load(self.dir)
        data.records = [r for r in data.records if r["set"] == "fit"]
        again = fit.fit_all(data)
        self.assertEqual(again["params"], self.p)
        self.assertEqual(again["noise"], self.result["noise"])
        self.assertEqual(again["checks"], [])

    def test_a_partial_session_keeps_the_defaults_for_the_rest(self):
        data = fit.load(self.dir)
        data.records = [r for r in data.records if r["kind"] == "ir"]
        res = fit.fit_all(data)
        self.assertIn("TAPE_W_CM", res["params"])
        self.assertNotIn("MOTOR_TAU_S", res["params"])
        self.assertTrue(any("motor lag" in s for s in res["not_measured"]))

    def test_a_run_that_missed_a_stripe_is_dropped_and_named(self):
        data = fit.load(self.dir)
        run = next(r for r in data.records if r.get("id") == "L5")   # a fit run
        times = fit.stripe_times(run)
        lost = (times[2][0] * 1e6, times[3][0] * 1e6)                # stripe 2 never seen
        kept, last = [], None
        for t, bits in run["events"]:
            if lost[0] <= t <= lost[1] + 500:
                bits = bits[:2] + "0" + bits[3:]
            kept.append((t, bits))
        run["events"] = kept
        res = fit.fit_all(data)
        self.assertTrue(any("L5" in w for w in res["warnings"]), res["warnings"])
        self.assertAlmostEqual(res["params"]["MOTOR_TAU_S"], self.truth["tau_s"], delta=0.015)

    def test_missing_tape_measure_values_are_named(self):
        data = fit.load(self.dir)
        del data.meas["timed"]["T2"]
        res = fit.fit_all(data)
        self.assertTrue(any("T2" in w for w in res["warnings"]), res["warnings"])

    def test_loader_refuses_made_up_data_unless_asked(self):
        path = os.path.join(self.dir, "calibration.json")
        with open(path, "w") as f:
            json.dump(self.result, f)
        with self.assertRaises(ValueError):
            calibrated.load(path)
        cfg, noise = calibrated.load(path, allow_synthetic=True)
        self.assertAlmostEqual(cfg.TAPE_W_CM, self.p["TAPE_W_CM"])
        self.assertAlmostEqual(cfg.wheel_speed(150), dict(self.p["MOTOR_TABLE"])[150])
        self.assertAlmostEqual(noise.sonar_sigma_cm, self.result["noise"]["sonar_sigma_cm"])
        self.assertEqual(cfg.with_(KP=1.0).wheel_speed(150), cfg.wheel_speed(150))


class TestTemplate(unittest.TestCase):

    def test_an_unfilled_template_does_not_crash_and_says_what_is_missing(self):
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d)
        make_synthetic.make_session(d, seed=3)
        shutil.copy(os.path.join(HERE, "measurements_template.json"), os.path.join(d, "measurements.json"))
        res = fit.fit_all(fit.load(d))
        text = " / ".join(res["warnings"] + res["not_measured"])
        for key in ("tape_width_cm", "box_width_cm", "ladder_edges_cm"):
            self.assertIn(key, text)
        self.assertTrue(res["synthetic"])          # the log itself still says so
        fit.report_md(res)


class TestLog(unittest.TestCase):

    def test_discard_removes_only_the_latest_run_with_that_id(self):
        text = ("run,L1,ladder,fit,90,90,100,10,5,0:00000\n"
                "discard,L1\n"
                "run,L1,ladder,fit,90,90,100,11,5,0:00000\n")
        records = fit.parse_log(text)
        self.assertEqual([r["n"] for r in records], [11])

    def test_a_run_done_again_after_arming_again_replaces_the_first_one(self):
        text = ("run,T1,timed,fit,110,110,3000,10,5,0:00000\n"
                "run,T2,timed,fit,110,110,3000,12,5,0:00000\n"
                "run,T1,timed,fit,110,110,3000,11,5,0:00000\n")
        records = fit.parse_log(text)
        self.assertEqual([(r["id"], r["n"]) for r in records], [("T2", 12), ("T1", 11)])

    def test_robot_settings_that_differ_from_the_twin_are_warned_about(self):
        same = "cfg,L_SCALE=1.0,R_SCALE=1.05,MIN_RUN_PWM=70,NODE_CREEP_CM=5.5\n"
        self.assertEqual(fit.settings_problems(fit.parse_log(same)), [])
        other = "cfg,L_SCALE=1.0,R_SCALE=1.12,MIN_RUN_PWM=70,NODE_CREEP_CM=4.0\n"
        text = " / ".join(fit.settings_problems(fit.parse_log(other)))
        self.assertIn("R_SCALE", text)
        self.assertIn("NODE_CREEP_CM", text)

    def test_a_glitch_in_the_first_sample_is_not_a_stripe_edge(self):
        run = dict(events=[(0, "00100"), (100, "00000"), (150000, "00100"), (450000, "00000")])
        self.assertEqual(fit.stripe_times(run), [(0.15, True), (0.45, False)])

    def test_a_flicker_just_after_the_start_is_not_a_stripe_edge(self):
        run = dict(events=[(0, "00000"), (2200, "00100"), (2305, "00000"), (150000, "00100"), (450000, "00000")])
        self.assertEqual(fit.stripe_times(run), [(0.15, True), (0.45, False)])

    def test_a_broken_line_is_reported_with_its_number(self):
        with self.assertRaisesRegex(ValueError, "line 2"):
            fit.parse_log("ir,fit,1.0,40,0,0,40,0,0\nrun,L1,ladder\n")


if __name__ == "__main__":
    unittest.main(verbosity=1)
