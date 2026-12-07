# test_sim_core.py -- tests for sim_core.py (run with: python3 test_sim_core.py
# or: python3 -m unittest test_sim_core). Plain unittest, no external libraries.

import unittest
import sim_core                 # (also makes grid_nav importable from ../)
import grid_nav
from grid_nav import N, E, S, W


class TestWorldBasics(unittest.TestCase):

    def test_start_on_obstacle_rejected(self):
        with self.assertRaises(ValueError):
            sim_core.World(obstacles={(0, 0)}, start=(0, 0))

    def test_do_updates_pose_and_counters(self):
        w = sim_core.World(obstacles=set(), start=(0, 0), heading=S)
        w.do('F')                            # (0,0) facing S -> (1,0)
        w.do('L')                            # S + left = E
        self.assertEqual((w.node, w.heading), ((1, 0), E))
        self.assertEqual((w.moves, w.turns), (1, 1))
        self.assertEqual(w.log, ['F', 'L'])

    def test_forward_off_grid_raises(self):
        w = sim_core.World(obstacles=set(), start=(0, 0), heading=N)
        with self.assertRaises(RuntimeError):
            w.do('F')                        # north of row 0 is off the grid

    def test_forward_into_obstacle_raises(self):
        w = sim_core.World(obstacles={(1, 0)}, start=(0, 0), heading=S)
        with self.assertRaises(RuntimeError):
            w.do('F')

    def test_sonar_sees_only_the_node_ahead(self):
        # obstacle at (1,1); robot at (0,0): facing S it must NOT see it,
        # robot at (0,1) facing S it MUST see it.
        w = sim_core.World(obstacles={(1, 1)}, start=(0, 0), heading=S)
        self.assertFalse(w.blocked_ahead())
        w2 = sim_core.World(obstacles={(1, 1)}, start=(0, 1), heading=S)
        self.assertTrue(w2.blocked_ahead())
        self.assertEqual(w.sonar_checks, 1)

    def test_sonar_off_grid_is_clear(self):
        w = sim_core.World(obstacles=set(), start=(0, 0), heading=N)
        self.assertFalse(w.blocked_ahead())  # off-grid ahead -> nothing there


class TestRun(unittest.TestCase):

    def test_empty_grid_arrives_by_shortest_path(self):
        w = sim_core.World(obstacles=set(), start=(0, 0), heading=S, goal=(2, 2))
        r = w.run()
        self.assertEqual(r.status, grid_nav.ARRIVED)
        self.assertEqual(r.node, (2, 2))
        self.assertEqual(r.moves, 4)         # shortest path on 3x3 corner->corner
        self.assertEqual(r.learned, set())   # nothing to discover

    def test_detour_around_center_obstacle(self):
        # start facing the obstacle so the straight route goes through (1,1)
        w = sim_core.World(obstacles={(1, 1)}, start=(0, 1), heading=S, goal=(2, 1))
        r = w.run()
        self.assertEqual(r.status, grid_nav.ARRIVED)
        self.assertEqual(r.node, (2, 1))
        self.assertEqual(r.learned, {(1, 1)})  # it DISCOVERED the obstacle
        self.assertEqual(r.moves, 4)           # detour: 4 moves instead of 2
        self.assertNotIn((1, 1), self._visited(w))

    def test_blocked_goal_reports_no_path(self):
        # goal itself is an obstacle; navigate must give up without crashing
        w = sim_core.World(obstacles={(2, 2)}, start=(0, 0), heading=S, goal=(2, 2))
        r = w.run()
        self.assertEqual(r.status, grid_nav.NO_PATH)
        self.assertNotEqual(r.node, (2, 2))

    def test_walled_in_goal_reports_no_path(self):
        # corner goal (2,2) with both neighbours blocked -> truly unreachable
        w = sim_core.World(obstacles={(1, 2), (2, 1)}, start=(0, 0), heading=S, goal=(2, 2))
        r = w.run()
        self.assertEqual(r.status, grid_nav.NO_PATH)

    def test_counters_match_the_log(self):
        w = sim_core.World(obstacles={(1, 1)}, start=(0, 0), heading=S, goal=(2, 2))
        r = w.run()
        self.assertEqual(r.moves, r.log.count('F'))
        self.assertEqual(r.turns, sum(r.log.count(c) for c in 'LRU'))
        # one sonar check before every F, plus one per discovered obstacle
        self.assertEqual(r.sonar_checks, r.moves + len(r.learned))

    def test_event_log_replays_to_final_pose(self):
        # a UI replaying only the 'cmd' events must end at the same pose
        w = sim_core.World(obstacles={(1, 1)}, start=(0, 1), heading=S, goal=(2, 1))
        r = w.run()
        node, heading = (0, 1), S
        for ev in w.events:
            if ev[0] == 'cmd':
                node, heading = grid_nav.apply_cmd(node, heading, ev[1])
                self.assertEqual((node, heading), (ev[2], ev[3]))  # matches event
        self.assertEqual((node, heading), (r.node, r.heading))

    def _visited(self, world):
        """All nodes the robot stood on, replayed from the event log."""
        nodes = [world.events[0][1]]         # the 'start' event
        for ev in world.events:
            if ev[0] == 'cmd' and ev[1] == 'F':
                nodes.append(ev[2])
        return nodes


class TestGridSize(unittest.TestCase):

    def setUp(self):
        self.old = grid_nav.ROWS, grid_nav.COLS

    def tearDown(self):
        grid_nav.ROWS, grid_nav.COLS = self.old

    def test_default_goal_follows_rows_cols(self):
        # regression: the default goal used to be frozen at import time
        self.assertEqual(sim_core.World(set()).goal, (2, 2))
        grid_nav.ROWS, grid_nav.COLS = 4, 6
        w = sim_core.World(set(), heading=S)
        self.assertEqual(w.goal, (3, 5))
        r = w.run()
        self.assertEqual((r.status, r.node, r.moves), (grid_nav.ARRIVED, (3, 5), 8))

    def test_random_obstacles_follow_rows_cols(self):
        grid_nav.ROWS, grid_nav.COLS = 5, 5
        obs = sim_core.random_obstacles(24, start=(0, 0), seed=1)
        self.assertEqual(len(obs), 24)       # every node except the start


class TestRandomObstacles(unittest.TestCase):

    def test_never_on_start_and_repeatable(self):
        for seed in range(30):
            obs = sim_core.random_obstacles(3, start=(0, 0), seed=seed)
            self.assertEqual(len(obs), 3)
            self.assertNotIn((0, 0), obs)
            self.assertEqual(obs, sim_core.random_obstacles(3, (0, 0), seed))

    def test_many_random_worlds_never_crash(self):
        # whatever the layout, run() must end ARRIVED or NO_PATH -- never raise
        for seed in range(100):
            obs = sim_core.random_obstacles(2, start=(0, 0), seed=seed)
            w = sim_core.World(obs, start=(0, 0), heading=S, goal=(2, 2))
            r = w.run()
            self.assertIn(r.status, (grid_nav.ARRIVED, grid_nav.NO_PATH))
            if r.status == grid_nav.ARRIVED:
                self.assertEqual(r.node, (2, 2))


if __name__ == "__main__":
    unittest.main()
