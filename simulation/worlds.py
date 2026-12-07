# worlds.py -- harder worlds for the simulators (desktop only).
#
#   map generators   random density, corridors, rooms, wall with one gap
#   Dynamics         obstacles that move (random walkers), appear / disappear
#                    (flicker) or follow a script; used by grid mode AND the twin
#   TimedWorld       sim_core.World + a clock (action times measured on the twin),
#                    optional noisy sonar, optional Dynamics
#
# World changes happen only "between hops": after a finished 'F' and after a
# sonar check that said BLOCKED (time passes while the robot thinks). They never
# happen between a CLEAR check and the hop that follows it.

import random
from contextlib import contextmanager

import agv_config  # noqa: F401
import grid_nav
import sim_core


@contextmanager
def grid_size(rows, cols):
    """Temporarily set grid_nav.ROWS / COLS (module attributes, file untouched)."""
    old = grid_nav.ROWS, grid_nav.COLS
    grid_nav.ROWS, grid_nav.COLS = rows, cols
    try:
        yield
    finally:
        grid_nav.ROWS, grid_nav.COLS = old


# --------------------------------------------------------------- maps
def random_map(rows, cols, seed, density=0.2):
    rng = random.Random(seed)
    nodes = [(r, c) for r in range(rows) for c in range(cols) if (r, c) != (0, 0)]
    rng.shuffle(nodes)
    return set(nodes[:int(round(density * rows * cols))])       # the goal MAY be blocked


def wall_gap(rows, cols, seed):
    """One wall across the middle with exactly one gap."""
    rng = random.Random(seed)
    r = rows // 2
    gap = rng.randrange(cols)
    return {(r, c) for c in range(cols) if c != gap}


def corridors(rows, cols, seed):
    """Walls on every second row, gaps alternate sides -> a long serpentine."""
    rng = random.Random(seed)
    obs = set()
    third = max(1, cols // 3)
    side = rng.randrange(2)
    for r in range(1, rows - 1, 2):
        gap = rng.randrange(third) if side else cols - 1 - rng.randrange(third)
        side = 1 - side
        obs |= {(r, c) for c in range(cols) if c != gap}
    return obs


def rooms(rows, cols, seed):
    """Walls every few nodes in both directions, one door per wall segment."""
    rng = random.Random(seed)

    def cuts(n):
        if n < 7:
            return [n // 2]
        return [i for i in range(3, n - 1, 4)]

    wr, wc = cuts(rows), cuts(cols)
    obs = {(r, c) for r in wr for c in range(cols)} | {(r, c) for c in wc for r in range(rows)}

    def segments(n, walls):
        edges = [-1] + walls + [n]
        return [list(range(a + 1, b)) for a, b in zip(edges, edges[1:]) if b - a > 1]

    for r in wr:
        for seg in segments(cols, wc):
            obs.discard((r, rng.choice(seg)))
    for c in wc:
        for seg in segments(rows, wr):
            obs.discard((rng.choice(seg), c))
    obs.discard((0, 0))
    obs.discard((rows - 1, cols - 1))
    return obs


MAPS = {
    "random 10%": lambda r, c, s: random_map(r, c, s, 0.10),
    "random 20%": lambda r, c, s: random_map(r, c, s, 0.20),
    "random 30%": lambda r, c, s: random_map(r, c, s, 0.30),
    "wall+gap": wall_gap,
    "corridors": corridors,
    "rooms": rooms,
}


# --------------------------------------------------------------- dynamics
class Dynamics:
    """Changes the obstacle set between hops. Deterministic for a given seed.

    walkers     how many of the initial obstacles wander (the rest stand still)
    p_move      chance a walker moves one node on a tick
    p_flicker   chance per tick that one static obstacle disappears or (re)appears
    script      [(tick, 'add' | 'remove', node), (tick, 'move', a, b), ...]
    The robot's node and the goal are never entered.
    """

    def __init__(self, rows, cols, obstacles, goal, seed=0, walkers=0, p_move=0.5,
                 p_flicker=0.0, script=()):
        self.rows, self.cols, self.goal = rows, cols, goal
        self.rng = random.Random(seed * 1000003 + 17)
        order = sorted(obstacles)
        self.rng.shuffle(order)
        self.walkers = order[:walkers]
        self.static = set(order[walkers:])
        self.hidden = []
        self.p_move, self.p_flicker = p_move, p_flicker
        self.script = sorted(script, key=lambda e: e[0])
        self.tick = 0

    @property
    def obstacles(self):
        return self.static | set(self.walkers)

    def _free(self, n, robot):
        return (0 <= n[0] < self.rows and 0 <= n[1] < self.cols and n != robot
                and n != self.goal and n not in self.static and n not in self.walkers)

    def step(self, robot):
        """Advance one tick; returns the new obstacle set."""
        self.tick += 1
        rng = self.rng
        for ev in [e for e in self.script if e[0] == self.tick]:
            if ev[1] == 'add' and self._free(ev[2], robot):
                self.static.add(ev[2])
            elif ev[1] == 'remove':
                self.static.discard(ev[2])
            elif ev[1] == 'move' and ev[2] in self.static and self._free(ev[3], robot):
                self.static.discard(ev[2])
                self.static.add(ev[3])
        for i, w in enumerate(self.walkers):
            if rng.random() < self.p_move:
                opts = [n for n in (grid_nav.step(w, h) for h in range(4)) if self._free(n, robot)]
                if opts:
                    self.walkers[i] = rng.choice(opts)
        if self.p_flicker and rng.random() < self.p_flicker:
            if self.static and (not self.hidden or rng.random() < 0.5):
                n = rng.choice(sorted(self.static))
                self.static.discard(n)
                self.hidden.append(n)
            elif self.hidden:
                n = self.hidden.pop(rng.randrange(len(self.hidden)))
                if self._free(n, robot):
                    self.static.add(n)
                else:
                    self.hidden.append(n)
        return self.obstacles


# --------------------------------------------------------------- timed grid world
class Crash(RuntimeError):
    pass


class TimedWorld(sim_core.World):
    """sim_core.World with a clock, optional sonar noise and optional Dynamics.

    costs   planners.Costs (seconds per action, measured on the twin)
    sonar   None for a perfect sonar, or (p_hit_if_occupied, p_hit_if_free, rng)
    """

    def __init__(self, obstacles, start, heading, goal, costs, dynamics=None, sonar=None):
        sim_core.World.__init__(self, obstacles, start, heading, goal)
        self.costs = costs
        self.dynamics = dynamics
        self.sonar = sonar
        self.t = 0.0
        if dynamics:
            self.obstacles = set(dynamics.obstacles)

    def clock(self):
        return self.t

    def _tick(self):
        if self.dynamics:
            new = self.dynamics.step(self.node)
            if new != self.obstacles:
                self.obstacles = set(new)
                self.events.append(('world', frozenset(new)))

    def do(self, cmd):
        try:
            sim_core.World.do(self, cmd)
        except RuntimeError as e:
            raise Crash(str(e))
        self.t += self.costs.cmd(cmd)
        if cmd == 'F':
            self._tick()

    def blocked_ahead(self):
        self.sonar_checks += 1
        self.t += self.costs.SONAR
        ahead = grid_nav.step(self.node, self.heading)
        hit = ahead in self.obstacles
        if self.sonar:
            p_occ, p_free, rng = self.sonar
            hit = rng.random() < (p_occ if hit else p_free)
        self.events.append(('sonar', ahead, hit))
        if hit:
            self._tick()
        return hit
