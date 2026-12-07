# missions.py -- one entry point for "run this mission" in grid mode or twin
# mode, with any planner / belief model / dynamic world. Used by sim_ui.py and
# experiments.py so both run exactly the same code.

import random

from agv_config import DEFAULT, Noise
import explore
import grid_nav
import grid_nav_patch
import navigate_plus
import planners
import recording
import sensing
import twin
import worlds

PLANNER_NAMES = ("gridnav", "bfs", "astar", "dstar", "time", "explore")
PLANNER_LABEL = {"gridnav": "grid_nav", "bfs": "BFS", "astar": "A*", "dstar": "D* Lite",
                 "time": "TIME", "explore": "EXPLORE+RUN"}
BELIEF_NAMES = ("single", "nofm", "logodds")
BELIEF_LABEL = {"single": "single check", "nofm": "2-of-3", "logodds": "log-odds"}


class Spec:
    """Everything that defines one mission."""

    def __init__(self, rows=3, cols=3, obstacles=(), start=(0, 0), heading=grid_nav.S, goal=None,
                 planner="gridnav", belief="single", expiry_s=None, patience=0,
                 dynamics=None, noise=None, seed=0, cfg=DEFAULT, trust_map=True, retries=0):
        self.retries = retries              # only for planner "gridnav": use the proposed diff
        self.rows, self.cols = rows, cols
        self.obstacles = set(obstacles)
        self.start, self.heading = start, heading
        self.goal = goal if goal is not None else (rows - 1, cols - 1)
        self.planner, self.belief = planner, belief
        self.expiry_s, self.patience = expiry_s, patience
        self.dynamics = dynamics            # None or dict(walkers=, p_move=, p_flicker=, script=)
        self.noise = noise or Noise()
        self.seed, self.cfg = seed, cfg
        self.trust_map = trust_map

    def make_dynamics(self):
        if not self.dynamics:
            return None
        return worlds.Dynamics(self.rows, self.cols, self.obstacles, self.goal, self.seed, **self.dynamics)


class Stats:
    """Filled in by the navigator; read by the experiments and the HUD."""

    def __init__(self):
        self.plans = self.expansions = 0
        self.runtime = 0.0
        self.t_explore = self.t_run = None
        self.belief = set()
        self.checks = 0


def make_navigator(spec, stats, clock, on_plan=None, on_belief=None, on_phase=None):
    """-> nav(node, heading, goal, do, blocked_ahead) -> (status, node, heading)"""
    rows, cols, costs = spec.rows, spec.cols, planners.measure_costs(spec.cfg)

    def belief_cb(s):
        stats.belief = set(s)
        if on_belief:
            on_belief(stats.belief)

    def nav(node, heading, goal, do, blocked_ahead):
        if spec.planner == "gridnav":                   # the unchanged baseline
            pose = [node, heading]
            belief = set()

            def do2(cmd):
                do(cmd)
                pose[0], pose[1] = grid_nav.apply_cmd(pose[0], pose[1], cmd)

            def ba2():
                hit = blocked_ahead()
                if hit:
                    belief_cb(belief | {grid_nav.step(pose[0], pose[1])})
                return hit

            if spec.retries:                            # the PROPOSED diff, patched copy
                mod = grid_nav_patch.patched_module()
                mod.ROWS, mod.COLS = rows, cols
                return mod.navigate(node, heading, goal, do2, ba2, belief, spec.retries)
            with worlds.grid_size(rows, cols):
                return grid_nav.navigate(node, heading, goal, do2, ba2, belief)
        if spec.planner == "explore":
            st, n, h, info = explore.explore_then_run(
                node, heading, goal, do, blocked_ahead, rows, cols, costs, spec.trust_map,
                clock, on_plan, belief_cb, on_phase)
            stats.plans, stats.expansions = info["plans"], info["expansions"]
            stats.runtime = info["runtime"]
            stats.t_explore, stats.t_run = info["t_explore"], info["t_run"]
            return st, n, h
        p = planners.make_planner(spec.planner, rows, cols, goal, costs)
        b = sensing.make_belief(spec.belief, spec.noise, spec.cfg.SONAR_SAMPLES, spec.expiry_s,
                                spec.cfg.SONAR_BLOCK_CM)
        try:
            return navigate_plus.navigate_plus(node, heading, goal, do, blocked_ahead, p, b, clock,
                                               spec.patience, on_plan, belief_cb)
        finally:
            stats.plans, stats.expansions, stats.runtime = p.n_plans, p.n_expanded, p.runtime
            stats.checks = b.checks
    return nav


def _plan_snapshot(planner, path):
    return {"name": planner.name, "expanded": tuple(planner.expanded), "frontier": tuple(planner.frontier),
            "g": dict(planner.g), "path": tuple(path) if path else (), "meaning": planner.g_meaning}


def optimal(spec, obstacles=None):
    """(moves, seconds) of the best route with the FULL map known, or (None, None)."""
    obs = spec.obstacles if obstacles is None else obstacles
    costs = planners.measure_costs(spec.cfg)
    b = planners.BFS(spec.rows, spec.cols, spec.goal)
    b.blocked = set(obs)
    path = b.plan(spec.start, spec.heading)
    if path is None:
        return None, None
    t = planners.TimePlanner(spec.rows, spec.cols, spec.goal, costs)
    t.blocked = set(obs)
    t.plan(spec.start, spec.heading)
    return len(path) - 1, t.last_cost


class Out:
    """Result of one mission (both modes)."""
    __slots__ = ("outcome", "success", "moves", "turns", "sonar", "time", "plans", "expansions",
                 "runtime", "opt_moves", "opt_time", "t_explore", "t_run", "commands", "rec", "detail")


def _finish(out, spec, stats, final_obstacles):
    out.plans, out.expansions, out.runtime = stats.plans, stats.expansions, stats.runtime
    out.t_explore, out.t_run = stats.t_explore, stats.t_run
    out.opt_moves, out.opt_time = optimal(spec, final_obstacles)
    return out


def run_grid(spec, record=False):
    """Abstract grid mission on worlds.TimedWorld. record=True adds out.rec."""
    costs = planners.measure_costs(spec.cfg)
    sonar = None
    n = spec.noise
    if n.sonar_miss or n.sonar_false_pos:
        a, b = sensing.check_probs(n, spec.cfg.SONAR_SAMPLES, spec.cfg.SONAR_BLOCK_CM)
        sonar = (a, b, random.Random(spec.seed * 31 + 7))
    stats = Stats()
    out = Out()
    out.rec = None
    out.detail = ""
    with worlds.grid_size(spec.rows, spec.cols):
        w = worlds.TimedWorld(spec.obstacles, spec.start, spec.heading, spec.goal, costs,
                              spec.make_dynamics(), sonar)
        ev = w.events
        nav = make_navigator(
            spec, stats, w.clock,
            (lambda p, path: ev.append(('plan', _plan_snapshot(p, path)))) if record else None,
            (lambda s: ev.append(('belief', frozenset(s)))) if record else None,
            (lambda name: ev.append(('phase', name))) if record else None)
        try:
            status, node, hd = nav(spec.start, spec.heading, spec.goal, w.do, w.blocked_ahead)
        except worlds.Crash:
            status = "CRASH"
        truly = grid_nav.bfs(spec.start, spec.goal, w.obstacles) is not None
    if status == "CRASH":
        out.outcome, out.success = "CRASH", False
    elif status == grid_nav.ARRIVED:
        out.outcome, out.success = "ARRIVED", True
    else:
        out.outcome, out.success = ("FALSE_NO_PATH", False) if truly else ("NO_PATH", True)
    out.moves, out.turns, out.sonar, out.time = w.moves, w.turns, w.sonar_checks, w.t
    out.commands = w.log
    _finish(out, spec, stats, w.obstacles)
    if record:
        out.rec = recording.from_world(w, out.outcome, out.success, spec.rows, spec.cols,
                                       spec.cfg.NODE_SPACING_CM, spec.obstacles)
    return out


def run_twin(spec, record=False):
    """The same mission on the continuous twin."""
    stats = Stats()
    rec = twin.run_mission(
        spec.obstacles, spec.start, spec.heading, spec.goal, spec.rows, spec.cols, spec.cfg,
        spec.noise, spec.seed, record,
        navigator=lambda clock, on_plan, on_belief, on_phase: make_navigator(
            spec, stats, clock,
            (lambda p, path: on_plan(_plan_snapshot(p, path))) if record else None,
            on_belief, on_phase if record else None),
        dynamics=spec.make_dynamics())
    out = Out()
    out.rec = rec if record else None
    out.outcome, out.success, out.detail = rec.outcome, rec.success, rec.detail
    out.commands = rec.commands
    out.moves = sum(1 for c in rec.commands if c == 'F')
    out.turns = len(rec.commands) - out.moves
    out.sonar, out.time = rec.n_sonar, rec.sim_time
    return _finish(out, spec, stats, rec.final_obstacles)


def run(spec, mode="grid", record=False):
    return run_twin(spec, record) if mode == "twin" else run_grid(spec, record)
