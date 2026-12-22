import json
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
for p in (os.path.join(ROOT, "web"), os.path.join(ROOT, "simulation"), ROOT):
    sys.path.insert(0, p)

import bridge


def call(fn, **kw):
    return json.loads(fn(json.dumps(kw)))


class TestDrive(unittest.TestCase):
    def test_one_box_arrives_and_replans(self):
        m = call(bridge.drive, rows=3, cols=3, obstacles=[[1, 0]], noise=0, seed=0)
        self.assertEqual((m["outcome"], m["success"]), ("ARRIVED", True))
        self.assertGreater(len(m["frames"]), 100)
        self.assertEqual(len(m["frames"][0]), 7)
        paths = [e[2] for e in m["events"] if e[1] == "path"]
        self.assertGreaterEqual(len(paths), 2)
        self.assertNotIn([1, 0], paths[-1])
        self.assertTrue(all(0 <= e[0] < len(m["frames"]) for e in m["events"]))

    def test_walled_in_start_reports_no_path(self):
        m = call(bridge.drive, rows=3, cols=3, obstacles=[[1, 0], [0, 1]], noise=0, seed=0)
        self.assertEqual(m["outcome"], "NO_PATH")

    def test_box_on_goal_reports_no_path(self):
        m = call(bridge.drive, rows=3, cols=3, obstacles=[[2, 2]], noise=0, seed=0)
        self.assertEqual(m["outcome"], "NO_PATH")

    def test_box_on_start_is_refused(self):
        m = call(bridge.drive, rows=3, cols=3, obstacles=[[0, 0]], noise=0, seed=0)
        self.assertIn("error", m)

    def test_grid_size_is_limited(self):
        self.assertIn("error", call(bridge.drive, rows=9, cols=9, obstacles=[], noise=0, seed=0))

    def test_five_by_five(self):
        m = call(bridge.drive, rows=5, cols=5, obstacles=[], noise=0, seed=0)
        self.assertEqual(m["outcome"], "ARRIVED")


class TestCompare(unittest.TestCase):
    def test_every_recorded_mission_matches(self):
        runs = call(bridge.list_runs)
        self.assertEqual(len(runs), 17)
        self.assertTrue(all(r["same"] for r in runs), [r["id"] for r in runs if not r["same"]])

    def test_one_comparison(self):
        c = call(bridge.compare_run, id="runA_box_1_0")
        self.assertEqual(len(c["rows"]), 11)
        self.assertAlmostEqual(c["real"]["duration"], 8.30, places=2)
        self.assertAlmostEqual(c["twin"]["duration"], 8.44, places=2)
        self.assertIn("NO DIVERGENCE", c["verdict"])

    def test_unknown_run(self):
        self.assertIn("error", call(bridge.compare_run, id="../../etc/passwd"))


class TestFleet(unittest.TestCase):
    def test_every_preset_at_every_size_has_no_collisions(self):
        for p in call(bridge.fleet_presets):
            for n in range(p["min_n"], p["max_n"] + 1):
                for planner in ("prioritized", "cbs", "independent"):
                    f = call(bridge.fleet, name=p["name"], n=n, planner=planner, seed=0)
                    where = (p["name"], n, planner)
                    self.assertNotIn("error", f, where)
                    self.assertEqual(f["result"]["collisions"], 0, where)
                    self.assertEqual(len(f["frames"]), n, where)


if __name__ == "__main__":
    unittest.main()
