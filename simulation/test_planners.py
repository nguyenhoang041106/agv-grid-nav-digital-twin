# test_planners.py -- tests for planners, sensing, navigate_plus, worlds,
# explore, missions and the proposed grid_nav diff.
#   python test_planners.py

import random
import unittest

from agv_config import Noise, noise_level
import explore
import grid_nav
import grid_nav_patch
import missions as M
import navigate_plus
import planners as P
import sensing
import sim_core
import worlds
from grid_nav import N, E, S, W

UNIT4 = ("bfs", "astar", "dstar", "time")


def random_case(rng, lo=2, hi=9):
    r, c = rng.randint(lo, hi), rng.randint(lo, hi)
    nodes = [(i, j) for i in range(r) for j in range(c)][1:]
    return r, c, set(rng.sample(nodes, rng.randint(0, len(nodes) // 3))), rng.randrange(4)


class TestPlanners(unittest.TestCase):

    def test_paths_are_shortest_and_bfs_equals_grid_nav(self):
        rng = random.Random(1)
        for _ in range(400):
            r, c, obs, hd = random_case(rng)
            goal = (r - 1, c - 1)
            with worlds.grid_size(r, c):
                ref = grid_nav.bfs((0, 0), goal, obs, hd)
            for name in UNIT4:
                p = P.make_planner(name, r, c, goal, P.UNIT if name == "time" else None)
                for o in obs:
                    p.set_blocked(o)
                path = p.plan((0, 0), hd)
                if name == "bfs":
                    self.assertEqual(path, ref)                     # identical, tie-breaks included
                self.assertEqual(path is None, ref is None, name)
                if ref:
                    self.assertEqual(len(path), len(ref), name)     # all are shortest
                    self.assertEqual((path[0], path[-1]), ((0, 0), goal))
                    self.assertFalse(set(path) & obs)
                    for a, b in zip(path, path[1:]):
                        self.assertEqual(abs(a[0] - b[0]) + abs(a[1] - b[1]), 1)

    def test_dstar_lite_incremental_equals_fresh_search(self):
        # add AND remove obstacles while the start moves; the repaired search
        # must always give the same path length as a search from scratch
        rng = random.Random(2)
        for _ in range(60):
            r, c = rng.randint(4, 9), rng.randint(4, 9)
            goal = (r - 1, c - 1)
            d = P.DStarLite(r, c, goal)
            blocked = set()
            node = (0, 0)
            for _ in range(25):
                n = (rng.randrange(r), rng.randrange(c))
                if n not in (node, goal):
                    flag = n not in blocked
                    blocked ^= {n}
                    d.set_blocked(n, flag)
                fresh = P.BFS(r, c, goal)
                fresh.blocked = set(blocked)
                a, b = d.plan(node, N), fresh.plan(node, N)
                self.assertEqual(a is None, b is None)
                if a:
                    self.assertEqual(len(a), len(b))
                    node = a[1] if len(a) > 1 else node             # robot moves one step
                if node == goal:
                    break

    def test_dstar_lite_expands_less_when_replanning(self):
        tot = {"bfs": 0, "dstar": 0}
        for seed in range(40):
            obs = worlds.random_map(12, 12, seed, 0.2)
            for name in tot:
                tot[name] += M.run_grid(M.Spec(12, 12, obs, planner=name)).expansions
        self.assertLess(tot["dstar"] * 5, tot["bfs"])

    def test_measured_costs(self):
        c = P.measure_costs()
        self.assertAlmostEqual(c.F, 1.6, delta=0.15)                # one 30 cm hop
        self.assertAlmostEqual(c.SONAR, 0.12, delta=0.001)          # 3 pings x 40 ms
        self.assertTrue(0.5 < c.T90 < c.T180 < 2 * c.T90)

    def test_time_planner_prefers_fewer_turns(self):
        # staircase and L-shape have the same number of hops; TIME takes the L
        p = P.TimePlanner(4, 4, (3, 3))
        path = p.plan((0, 0), S)
        turns = sum(1 for a, b, c in zip(path, path[1:], path[2:])
                    if grid_nav.heading_of(a, b) != grid_nav.heading_of(b, c))
        self.assertEqual((len(path) - 1, turns), (6, 1))
        self.assertAlmostEqual(p.last_cost, 6 * (p.costs.F + p.costs.SONAR) + p.costs.T90, places=6)

    def test_overlay_data(self):
        for name in UNIT4:
            p = P.make_planner(name, 5, 5, (4, 4))
            p.set_blocked((2, 2))
            p.plan((0, 0), S)
            self.assertTrue(p.expanded and p.g, name)
            self.assertNotIn((2, 2), p.expanded)
            self.assertEqual(p.n_expanded, len(p.expanded))


class TestNavigateVariants(unittest.TestCase):

    def test_navigate_bfs_is_grid_nav_navigate(self):
        rng = random.Random(3)
        for _ in range(300):
            r, c, obs, hd = random_case(rng)
            goal = (r - 1, c - 1)
            with worlds.grid_size(r, c):
                ref = sim_core.World(obs, (0, 0), hd, goal)
                rr = ref.run()
                for name in UNIT4:
                    w = sim_core.World(obs, (0, 0), hd, goal)
                    belief = set()
                    st, node, _ = getattr(P, "navigate_" + name)((0, 0), hd, goal, w.do, w.blocked_ahead, belief)
                    self.assertEqual(st, rr.status, name)           # every planner is complete
                    self.assertTrue(belief <= obs)
                    if name == "bfs":
                        self.assertEqual((w.log, belief), (rr.log, rr.learned))   # command for command

    def test_same_planner_in_grid_and_twin(self):
        for name in UNIT4 + ("gridnav", "explore"):
            sp = M.Spec(4, 4, {(1, 1), (2, 2), (0, 3)}, planner=name)
            g, t = M.run_grid(sp), M.run_twin(sp)
            self.assertEqual((g.outcome, g.commands), (t.outcome, t.commands), name)
            self.assertAlmostEqual(g.time, t.time, delta=0.03 * t.time, msg=name)   # time model vs twin
            self.assertEqual((g.plans, g.expansions), (t.plans, t.expansions))


class TestSensing(unittest.TestCase):

    def test_check_probs(self):
        a, b = sensing.check_probs(Noise(), 3)
        self.assertEqual((a, b), (1.0, 0.0))
        a1, b1 = sensing.check_probs(noise_level(4), 1)
        a3, b3 = sensing.check_probs(noise_level(4), 3)
        self.assertTrue(a3 > a1 and b3 < b1)                        # more pings = better check
        self.assertAlmostEqual(a1, 0.92)

    def test_n_of_m(self):
        b = sensing.NofM(2, 3)
        b.begin((0, 1))
        self.assertEqual(b.update((0, 1), True, 0), sensing.AGAIN)
        self.assertEqual(b.update((0, 1), False, 0), sensing.AGAIN)
        self.assertEqual(b.update((0, 1), True, 0), sensing.BLOCKED)
        self.assertEqual(b.blocked(), {(0, 1)})
        b.begin((0, 2))
        b.update((0, 2), False, 0)
        self.assertEqual(b.update((0, 2), False, 0), sensing.FREE)

    def test_log_odds(self):
        good = sensing.LogOdds(0.99, 0.01)
        good.begin((1, 1))
        self.assertEqual(good.update((1, 1), True, 0), sensing.BLOCKED)     # good sensor: one check
        self.assertGreater(good.probability((1, 1)), 0.95)
        bad = sensing.LogOdds(0.75, 0.25)
        bad.begin((1, 1))
        for _ in range(3):
            self.assertEqual(bad.update((1, 1), True, 0), sensing.AGAIN)    # poor sensor: ask again
        self.assertEqual(bad.update((1, 1), True, 0), sensing.BLOCKED)      # 4 hits in a row

    def test_log_odds_never_clears_a_node_on_an_echo(self):
        # seen empty on two earlier visits, then a box moves in: the old "clear"
        # evidence must not outvote what the sonar hears right now
        b = sensing.LogOdds(0.999, 0.001)
        for _ in range(2):
            b.begin((1, 1))
            self.assertEqual(b.update((1, 1), False, 0), sensing.FREE)
        b.begin((1, 1))
        answers = [b.update((1, 1), True, 0)]
        while answers[-1] == sensing.AGAIN and len(answers) < 20:
            answers.append(b.update((1, 1), True, 0))
        self.assertEqual(answers[-1], sensing.BLOCKED, answers)

    def test_expiry_and_decay(self):
        b = sensing.Belief(expiry_s=10)
        b.update((1, 1), True, 0.0)
        self.assertEqual(b.blocked(9.9), {(1, 1)})
        self.assertEqual(b.blocked(10.0), set())
        l = sensing.LogOdds(0.99, 0.01, half_life_s=5)
        l.begin((1, 1))
        l.update((1, 1), True, 0.0)
        self.assertEqual(l.blocked(1.0), {(1, 1)})
        self.assertEqual(l.blocked(60.0), set())


class TestDynamicWorld(unittest.TestCase):

    def test_scripted_gate_needs_patience(self):
        # a wall with its gap closed; the script opens the gap on tick 6, just
        # after the robot has seen all three wall nodes blocked
        obs = {(1, 0), (1, 1), (1, 2)}
        dyn = dict(script=[(6, 'remove', (1, 1))])
        base = M.run_grid(M.Spec(3, 3, obs, planner="gridnav", dynamics=dyn))
        self.assertEqual(base.outcome, "FALSE_NO_PATH")             # grid_nav gives up for good
        patched = M.run_grid(M.Spec(3, 3, obs, planner="gridnav", retries=3, dynamics=dyn))
        plus = M.run_grid(M.Spec(3, 3, obs, planner="dstar", patience=3, dynamics=dyn))
        self.assertEqual((patched.outcome, plus.outcome), ("ARRIVED", "ARRIVED"))
        tw = M.run_twin(M.Spec(3, 3, obs, planner="dstar", patience=3, dynamics=dyn), record=True)
        self.assertEqual(tw.outcome, "ARRIVED")                     # same thing on the twin
        self.assertEqual(tw.rec.obstacles_at(0), frozenset(obs))
        self.assertEqual(tw.rec.obstacles_at(len(tw.rec.frames) - 1), frozenset({(1, 0), (1, 2)}))

    def test_walkers_never_cause_a_crash(self):
        for mode in ("grid", "twin"):
            for seed in range(60 if mode == "grid" else 25):
                obs = worlds.random_map(5, 5, seed, 0.2) - {(4, 4)}
                sp = M.Spec(5, 5, obs, planner="dstar", expiry_s=45.0, patience=3, seed=seed,
                            dynamics=dict(walkers=len(obs) // 2, p_move=0.5, p_flicker=0.3))
                self.assertNotEqual(M.run(sp, mode).outcome, "CRASH", (mode, seed))

    def test_exploration_among_moving_obstacles_never_crashes(self):
        # trust_map=False is what the UI passes in dynamic mode: a node that was
        # free a moment ago may hold a box now, in every phase of the mission
        for mode in ("grid", "twin"):
            for seed in range(60 if mode == "grid" else 25):
                obs = worlds.random_map(5, 5, seed, 0.2) - {(4, 4)}
                sp = M.Spec(5, 5, obs, planner="explore", trust_map=False, seed=seed,
                            dynamics=dict(walkers=(len(obs) + 1) // 2, p_move=0.5, p_flicker=0.25))
                self.assertNotEqual(M.run(sp, mode).outcome, "CRASH", (mode, seed))

    def test_dynamics_is_deterministic_and_keeps_rules(self):
        obs = worlds.random_map(6, 6, 5, 0.25) - {(5, 5)}
        a = worlds.Dynamics(6, 6, obs, (5, 5), 7, walkers=4, p_flicker=0.5)
        b = worlds.Dynamics(6, 6, obs, (5, 5), 7, walkers=4, p_flicker=0.5)
        rng = random.Random(0)
        for k in range(200):
            free = [(r, c) for r in range(6) for c in range(6) if (r, c) not in a.obstacles]
            robot = rng.choice(free)                                # the robot stands on a free node
            sa, sb = a.step(robot), b.step(robot)
            self.assertEqual(sa, sb)
            self.assertNotIn(robot, sa)
            self.assertNotIn((5, 5), sa)

    def test_maps(self):
        for name, fn in worlds.MAPS.items():
            for size in (5, 8, 13):
                for seed in range(20):
                    obs = fn(size, size, seed)
                    self.assertNotIn((0, 0), obs)
                    self.assertTrue(all(0 <= r < size and 0 <= c < size for r, c in obs))
                    if not name.startswith("random"):               # structured maps are solvable
                        with worlds.grid_size(size, size):
                            self.assertIsNotNone(grid_nav.bfs((0, 0), (size - 1, size - 1), obs), (name, size, seed))


class TestProposedDiff(unittest.TestCase):

    def test_diff_applies_and_default_is_unchanged(self):
        self.assertIn("retries=0", grid_nav_patch.diff_text())
        mod = grid_nav_patch.patched_module()
        rng = random.Random(4)
        for _ in range(200):
            r, c, obs, hd = random_case(rng)
            goal = (r - 1, c - 1)
            mod.ROWS, mod.COLS = r, c
            with worlds.grid_size(r, c):
                a = sim_core.World(obs, (0, 0), hd, goal)
                ra = a.run()
                b = sim_core.World(obs, (0, 0), hd, goal)
                st, node, h = mod.navigate((0, 0), hd, goal, b.do, b.blocked_ahead, set())
            self.assertEqual((st, b.log), (ra.status, ra.log))     # retries=0: identical behaviour

    def test_real_grid_nav_has_no_retries(self):
        self.assertEqual(grid_nav.navigate.__code__.co_argcount, 6)   # the file itself is untouched


class TestExplore(unittest.TestCase):

    def test_maps_everything_reachable(self):
        for seed in range(40):
            obs = worlds.random_map(6, 6, seed, 0.25)
            with worlds.grid_size(6, 6):
                w = worlds.TimedWorld(obs, (0, 0), S, (5, 5), P.measure_costs())
                st, node, hd, info = explore.explore_then_run((0, 0), S, (5, 5), w.do, w.blocked_ahead,
                                                              6, 6, clock=w.clock)
                reach = {(0, 0)}
                stack = [(0, 0)]
                while stack:
                    n = stack.pop()
                    for h in range(4):
                        v = grid_nav.step(n, h)
                        if grid_nav.in_grid(v) and v not in obs and v not in reach:
                            reach.add(v)
                            stack.append(v)
                self.assertEqual(info["free"], reach)
                self.assertTrue(info["blocked"] <= obs)
                self.assertEqual(st == grid_nav.ARRIVED, (5, 5) in reach)
                self.assertEqual(node, (5, 5) if (5, 5) in reach else (0, 0))

    def test_run_phase_is_not_slower_than_direct(self):
        for seed in range(30):
            obs = worlds.random_map(6, 6, seed, 0.2)
            d = M.run_grid(M.Spec(6, 6, obs, planner="time"))
            e = M.run_grid(M.Spec(6, 6, obs, planner="explore"))
            self.assertEqual(d.outcome, e.outcome)
            if d.outcome == "ARRIVED":
                self.assertLess(e.t_run, d.time + P.measure_costs().T180 + 1e-6)
                self.assertGreater(e.t_explore, 0)


if __name__ == "__main__":
    unittest.main()
