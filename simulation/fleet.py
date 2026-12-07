# fleet.py -- 2 to 6 AGVs on one tape grid (desktop only, no pygame).
#
#   Reservations     space-time reservation table: who is on which node at which
#                    step. It enforces the three classic conflicts:
#                      vertex     two AGVs on one node at the same step
#                      swap       two AGVs exchange nodes in one step
#                      following  an AGV enters a node another AGV left in the
#                                 SAME step (a node must be empty one full step
#                                 before somebody else may enter it)
#   plan_agent       space-time A* for one AGV: legs (go there, dwell), then stay
#                    or park out of the way; obeys reservations and constraints
#   plan_prioritized prioritized planning; when an AGV finds no path the order is
#                    changed and everything is planned again; last resort "hold"
#   plan_cbs         conflict-based search (optimal sum of costs), up to 4 AGVs
#   find_conflicts   conflicts inside a joint plan
#   check_history    INDEPENDENT collision check of what really happened
#   FleetSim         the executor: plan -> every AGV turns and checks its sonar ->
#                    move or learn an obstacle -> replan; deadlock / livelock
#                    detection and recovery; shared or private belief maps
#   GridBackend      abstract world (perfect sonar, action times measured on twin)
#   (fleet_twin.TwinBackend = the same executor on continuous digital twins)
#
# One fleet step = every AGV does at most one hop. Step length in seconds = the
# slowest AGV in that step (turn + sonar + hop, times measured on the twin).
# grid_nav.py is not modified; it is only used for headings and commands.

import bisect
import heapq
import math
import random
import time

import agv_config  # noqa: F401   (import path for grid_nav)
from agv_config import DEFAULT
import grid_nav
import planners
from recording import Frame, heading_angle

INF = float("inf")
_STEP = ((-1, 0), (0, 1), (1, 0), (0, -1))
PLANNERS = ("prioritized", "cbs", "independent")
PLANNER_LABEL = {"prioritized": "Prioritized", "cbs": "CBS (optimal)", "independent": "Independent + recovery"}
BELIEFS = ("shared", "private")
CBS_MAX_AGENTS = 4
IDLE_STEP_S = 1.0               # length of a step in which nobody drives (loading)


# =========================================================================== grid
class Grid:
    def __init__(self, rows, cols):
        self.rows, self.cols = rows, cols
        self.nodes = [(r, c) for r in range(rows) for c in range(cols)]
        self._nb = {}
        for n in self.nodes:
            self._nb[n] = [(n[0] + d[0], n[1] + d[1]) for d in _STEP
                           if 0 <= n[0] + d[0] < rows and 0 <= n[1] + d[1] < cols]
        self._dist = {}

    def nbrs(self, n):
        return self._nb[n]

    def dist_to(self, goal, blocked):
        """{node: hops to goal} over nodes that are not blocked (BFS from the goal)."""
        key = (goal, frozenset(blocked))
        d = self._dist.get(key)
        if d is None:
            if len(self._dist) > 4000:
                self._dist.clear()
            d = {}
            if goal not in blocked:
                d[goal] = 0
                queue = [goal]
                i = 0
                while i < len(queue):
                    u = queue[i]
                    i += 1
                    for v in self._nb[u]:
                        if v not in d and v not in blocked:
                            d[v] = d[u] + 1
                            queue.append(v)
            self._dist[key] = d
        return d


# =========================================================================== reservations
class Reservations:
    """Space-time reservation table."""

    def __init__(self):
        self.occ = {}           # (node, t) -> agent
        self.park = {}          # node -> (t_from, agent): stays there for ever
        self.times = {}         # node -> {agent: last reserved t}
        self.horizon = 0

    def claim(self, agent, node, t):
        self.occ[(node, t)] = agent
        d = self.times.setdefault(node, {})
        if d.get(agent, -1) < t:
            d[agent] = t
        if t > self.horizon:
            self.horizon = t

    def add_path(self, agent, path, t0=0):
        for k, n in enumerate(path):
            self.claim(agent, n, t0 + k)
        self.park[path[-1]] = (t0 + len(path) - 1, agent)

    def taken(self, node, t, me=None):
        a = self.occ.get((node, t))
        if a is not None and a != me:
            return True
        p = self.park.get(node)
        return p is not None and p[1] != me and t >= p[0]

    def can_move(self, u, v, t, me=None):
        """May `me` be on u at step t and on v at step t+1 (v == u: wait)?"""
        if self.taken(v, t + 1, me):                    # vertex conflict
            return False
        if v != u:
            if self.taken(v, t, me):                    # following (and swap): v not empty yet
                return False
            if self.taken(u, t + 1, me):                # somebody would follow into u
                return False
        return True

    def free_after(self, node, t, me=None):
        """Nobody else needs `node` at any step after t."""
        p = self.park.get(node)
        if p is not None and p[1] != me:
            return False
        for a, last in self.times.get(node, {}).items():
            if a != me and last > t:
                return False
        return True

    def heat(self):
        """node -> number of reserved steps (for the heatmap)."""
        h = {}
        for (n, _t) in self.occ:
            h[n] = h.get(n, 0) + 1
        return h


# =========================================================================== single agent
class Ask:
    """What one AGV has to do, as the planners see it.

    start   node at step 0
    legs    [(node, dwell_steps), ...] visited in order
    final   'stay' = the last leg node is where it stays for ever (a mission goal)
            'park' = after the legs go to any node where it is in nobody's way
    avoid   nodes it should not park on (stations)"""
    __slots__ = ("start", "legs", "final", "avoid")

    def __init__(self, start, legs=(), final="stay", avoid=()):
        self.start, self.legs, self.final, self.avoid = start, list(legs), final, avoid


def _st_search(G, start, t0, h, done, blocked, res, me, cons, limit):
    """Space-time A*. Returns the nodes for steps t0..t_end or None."""
    if done(start, t0):
        return [start]
    h0 = h(start)
    if h0 is None:
        return None
    heap = [(t0 + h0, h0, 0, t0, start)]
    parent = {(start, t0): None}
    cnt = 0
    while heap:
        _f, _h, _c, t, u = heapq.heappop(heap)
        if t > t0 and done(u, t):
            path = []
            s = (u, t)
            while s is not None:
                path.append(s[0])
                s = parent[s]
            path.reverse()
            return path
        if t >= limit:
            continue
        for v in [u] + G.nbrs(u):
            if v in blocked:
                continue
            key = (v, t + 1)
            if key in parent or (cons and key in cons):
                continue
            if res is not None and not res.can_move(u, v, t, me):
                continue
            hv = h(v)
            if hv is None:
                continue
            parent[key] = (u, t)
            cnt += 1
            heapq.heappush(heap, (t + 1 + hv, hv, cnt, t + 1, v))
    return None


def plan_agent(G, ask, blocked, res=None, me=None, cons=None):
    """Path [node at step 0, 1, ...] that ends where the AGV can stay for ever."""
    if cons and (ask.start, 0) in cons:
        return None
    cmax = {}
    horizon = res.horizon if res is not None else 0
    if cons:
        for (n, t) in cons:
            if cmax.get(n, -1) < t:
                cmax[n] = t
            if t > horizon:
                horizon = t
    limit0 = horizon + 2 * len(G.nodes) + 8

    def free(n, t):
        return not (cons and (n, t) in cons) and not (res is not None and res.taken(n, t, me))

    def forever(n, t):
        return cmax.get(n, -1) <= t and (res is None or res.free_after(n, t, me))

    path = [ask.start]
    legs = ask.legs
    for idx, (node, dwell) in enumerate(legs):
        last = idx == len(legs) - 1 and ask.final == "stay"
        dist = G.dist_to(node, blocked)
        if path[-1] not in dist:
            return None

        def done(u, t, node=node, dwell=dwell, last=last):
            if u != node:
                return False
            for k in range(1, dwell + 1):
                if not free(node, t + k):
                    return False
            if last:
                return forever(node, t + dwell)
            return res is None or not res.taken(node, t + dwell + 1, me)

        t0 = len(path) - 1
        seg = _st_search(G, path[-1], t0, dist.get, done, blocked, res, me, cons, t0 + limit0 + dwell)
        if seg is None:
            return None
        path += seg[1:] + [node] * dwell
    if ask.final != "stay" or not legs:
        t0 = len(path) - 1
        seg = None
        if ask.avoid:
            seg = _st_search(G, path[-1], t0, lambda n: 0,
                             lambda u, t: u not in ask.avoid and forever(u, t),
                             blocked, res, me, cons, t0 + limit0)
        if seg is None:
            seg = _st_search(G, path[-1], t0, lambda n: 0, forever, blocked, res, me, cons, t0 + limit0)
        if seg is None:
            return None
        path += seg[1:]
    return path


# =========================================================================== conflicts
def _pos(path, t):
    return path[t] if t < len(path) else path[-1]


def find_conflicts(paths, first=False):
    """Conflicts of a joint plan: [(kind, i, j, node, t_i, t_j)].
    vertex: i and j on `node` at step t.  follow: i on `node` at t_i = t_j + 1
    while j was on it at t_j (a swap shows up as two follow conflicts)."""
    out = []
    n = len(paths)
    T = max(len(p) for p in paths) if paths else 0
    for t in range(T):
        at = [_pos(p, t) for p in paths]
        nxt = [_pos(p, t + 1) for p in paths]
        for i in range(n):
            for j in range(i + 1, n):
                if at[i] == at[j]:
                    out.append(("vertex", i, j, at[i], t, t))
                    if first:
                        return out
        for i in range(n):
            for j in range(n):
                if i != j and nxt[i] == at[j] and at[i] != at[j] and nxt[j] != nxt[i]:
                    out.append(("follow", i, j, nxt[i], t + 1, t))
                    if first:
                        return out
    return out


def check_history(history):
    """Independent safety check of an executed run. history[t] = tuple of the
    node of every AGV after step t. Returns [(kind, step, i, j, node)]:
    'vertex', 'swap', 'following'. Empty list = no collision."""
    bad = []
    for t, now in enumerate(history):
        n = len(now)
        for i in range(n):
            for j in range(i + 1, n):
                if now[i] == now[j]:
                    bad.append(("vertex", t, i, j, now[i]))
        if t == 0:
            continue
        before = history[t - 1]
        for i in range(n):
            if now[i] == before[i]:
                continue
            for j in range(n):
                if i != j and now[i] == before[j]:
                    swap = now[j] == before[i]
                    bad.append(("swap" if swap else "following", t, i, j, now[i]))
    return bad


# =========================================================================== prioritized
def default_order(asks):
    """AGVs with work first, parked ones last."""
    return sorted(range(len(asks)), key=lambda i: (0 if asks[i].legs else 1, i))


def plan_prioritized(G, asks, beliefs, order=None, rng=None, tries=6):
    """Plan one AGV after the other; later ones avoid the reservations of earlier
    ones. If an AGV finds nothing it moves to the front and all is planned again
    (random order once an order repeats). After `tries` failures the AGV that
    still fails is HELD: it stays where it is and the others plan around it, so
    the result is always a conflict-free joint plan.
    -> (paths, reservations, info)"""
    n = len(asks)
    rng = rng or random.Random(0)
    order = list(order) if order else default_order(asks)
    held, seen = set(), {tuple(order)}
    info = {"tries": 0, "held": [], "order": order, "planner": "prioritized"}
    for attempt in range(tries + n + 1):
        info["tries"] += 1
        res = Reservations()
        for i in range(n):
            res.claim(i, asks[i].start, 0)
        paths = [None] * n
        fail = None
        for i in [k for k in order if k in held] + [k for k in order if k not in held]:
            p = [asks[i].start] if i in held else plan_agent(G, asks[i], beliefs[i], res, i)
            if p is None:
                fail = i
                break
            res.add_path(i, p)
            paths[i] = p
        if fail is None:
            info["held"], info["order"] = sorted(held), order
            return paths, res, info
        if attempt < tries - 1:
            order = [fail] + [k for k in order if k != fail]
            if tuple(order) in seen:
                rng.shuffle(order)
            seen.add(tuple(order))
        else:
            held.add(fail)
    raise RuntimeError("prioritized planning did not terminate")


# =========================================================================== CBS
def plan_cbs(G, asks, beliefs, max_nodes=20000, time_limit=1.0):
    """Conflict-based search. Every conflict (vertex or following) is split into
    two children with one extra (agent, node, step) constraint each, so swap
    conflicts need no special edge constraint. Minimises the sum of path lengths.
    -> (paths, info) or None (node / time limit reached, or no solution)."""
    n = len(asks)
    t_end = time.perf_counter() + time_limit
    paths = [plan_agent(G, asks[i], beliefs[i]) for i in range(n)]
    if any(p is None for p in paths):
        return None
    cons = [frozenset()] * n
    cost = sum(len(p) - 1 for p in paths)
    heap = [(cost, 0, cons, paths)]
    cnt = expanded = 0
    while heap:
        cost, _c, cons, paths = heapq.heappop(heap)
        conf = find_conflicts(paths, first=True)
        if not conf:
            return paths, {"planner": "cbs", "nodes": expanded, "cost": cost, "held": [],
                           "order": list(range(n)), "tries": 1}
        expanded += 1
        if expanded > max_nodes or time.perf_counter() > t_end:
            return None
        _kind, i, j, node, ti, tj = conf[0]
        for a, t in ((i, ti), (j, tj)):
            c2 = list(cons)
            c2[a] = cons[a] | {(node, t)}
            p = plan_agent(G, asks[a], beliefs[a], None, a, c2[a])
            if p is None:
                continue
            p2 = list(paths)
            p2[a] = p
            cnt += 1
            heapq.heappush(heap, (cost - (len(paths[a]) - 1) + len(p) - 1, cnt, c2, p2))
    return None


# =========================================================================== joint A*
def plan_joint(G, asks, beliefs, max_expand=25000, time_limit=1.5):
    """Last rung of the recovery ladder: A* in the JOINT state space of all AGVs
    (only sensible for a few AGVs on a small grid). It finds the shuffles that
    prioritized planning cannot express and that make CBS explode, for example
    an AGV that must leave its own goal to let another one out of a dead end.
    Every AGV only has to reach its first target. -> (paths, info) or None."""
    n = len(asks)
    targets = [a.legs[0][0] if a.legs else None for a in asks]
    dist = [G.dist_to(t, beliefs[i]) if t is not None else None for i, t in enumerate(targets)]
    start = tuple(a.start for a in asks)

    def h(st):
        tot = 0
        for i in range(n):
            if dist[i] is not None:
                d = dist[i].get(st[i])
                if d is None:
                    return None
                tot += d
        return tot

    h0 = h(start)
    if h0 is None:
        return None
    heap = [(h0, 0, 0, start)]
    parent = {start: None}
    cnt = expanded = 0
    t_end = time.perf_counter() + time_limit
    while heap:
        _f, g, _c, st = heapq.heappop(heap)
        if all(targets[i] is None or st[i] == targets[i] for i in range(n)):
            seq = []
            while st is not None:
                seq.append(st)
                st = parent[st]
            seq.reverse()
            return ([[s[i] for s in seq] for i in range(n)],
                    {"planner": "joint", "nodes": expanded, "held": [], "order": list(range(n)), "tries": 1})
        expanded += 1
        if expanded > max_expand or time.perf_counter() > t_end:
            return None
        now = set(st)
        opts = [[st[i]] + [v for v in G.nbrs(st[i]) if v not in now and v not in beliefs[i]] for i in range(n)]

        def rec(i, acc, used):
            if i == n:
                yield tuple(acc)
                return
            for v in opts[i]:
                if v not in used:
                    used.add(v)
                    acc.append(v)
                    yield from rec(i + 1, acc, used)
                    acc.pop()
                    used.discard(v)

        for nx in rec(0, [], set()):
            if nx in parent:
                continue
            hv = h(nx)
            if hv is None:
                continue
            parent[nx] = st
            cnt += 1
            heapq.heappush(heap, (g + 1 + hv, g + 1, cnt, nx))
    return None


# =========================================================================== recording
class FleetRec:
    """Frames of every AGV (same length) + events, for the UI."""

    def __init__(self, mode, rows, cols, spacing, n, obstacles, known, dt):
        self.mode, self.rows, self.cols, self.spacing, self.n = mode, rows, cols, spacing, n
        self.obstacles, self.known = frozenset(obstacles), frozenset(known)
        self.dt = dt
        self.frames = [[] for _ in range(n)]
        self.events = []
        self._idx = None
        self._keys = {}
        self.status = "RUNNING"

    @property
    def nframes(self):
        return len(self.frames[0]) if self.frames else 0

    @property
    def duration(self):
        return self.frames[0][-1].t if self.nframes else 0.0

    def add(self, kind, data=None):
        self.events.append((max(0, self.nframes - 1), kind, data))
        self._idx = None
        self._keys = {}

    def _index(self):
        if self._idx is None:
            self._idx = {}
            for i, kind, data in self.events:
                self._idx.setdefault(kind, []).append((i, data))
        return self._idx

    def _k(self, kind, frame_i):
        lst = self._index().get(kind, [])
        if kind not in self._keys:
            self._keys[kind] = [e[0] for e in lst]
        return lst, bisect.bisect_right(self._keys[kind], frame_i)

    def last(self, kind, frame_i, default=None):
        lst, k = self._k(kind, frame_i)
        return lst[k - 1][1] if k else default

    def upto(self, kind, frame_i):
        lst, k = self._k(kind, frame_i)
        return [e[1] for e in lst[:k]]


def _ease(u):
    return u * u * (3 - 2 * u)


class StepResult:
    __slots__ = ("hit", "moved", "heading", "fault", "cm")

    def __init__(self, hit, moved, heading, fault=None, cm=999.0):
        self.hit, self.moved, self.heading, self.fault, self.cm = hit, moved, heading, fault, cm


class GridBackend:
    """Abstract world: perfect sonar; another AGV on the next node reads as
    blocked; action times are the ones measured on the digital twin."""
    mode = "grid"

    def __init__(self, sim, record):
        self.sim = sim
        self.costs = planners.measure_costs(sim.cfg)
        self.rec = None
        if record:
            self.rec = FleetRec("grid", sim.rows, sim.cols, sim.cfg.NODE_SPACING_CM, sim.n,
                                sim.obstacles, sim.known, 0.02)
            self.th = [heading_angle(a.heading) for a in sim.agents]
            self.odo = [0.0] * sim.n
            self.t = 0.0
            for a in sim.agents:
                self._emit(a.i, a.node, a.node, 0.0, self.th[a.i], "IDLE", None, a)

    def _emit(self, i, n0, n1, u, th, state, sonar, a):
        s = self.sim.cfg.NODE_SPACING_CM
        x = (n0[1] + (n1[1] - n0[1]) * u) * s
        y = (n0[0] + (n1[0] - n0[0]) * u) * s
        self.rec.frames[i].append(Frame(self.t, x, y, th, None, 0, 0, state, sonar, a.node, a.heading, self.odo[i]))

    def execute(self, acts, labels):
        sim, c = self.sim, self.costs
        out, plan = {}, {}
        longest = 0.0
        for i, (nxt, allow) in acts.items():
            a = sim.agents[i]
            want = grid_nav.heading_of(a.node, nxt)
            turn = grid_nav.turn_cmd(a.heading, want)
            hit = (not allow) or nxt in sim.obstacles
            dur = (c.cmd(turn) if turn else 0.0) + c.SONAR + (0.0 if hit else c.F)
            longest = max(longest, dur)
            out[i] = StepResult(hit, not hit, want)
            plan[i] = (nxt, turn, hit)
        duration = longest if acts else IDLE_STEP_S
        if self.rec is not None:
            self._frames(plan, labels, duration)
        return out, duration

    def _frames(self, plan, labels, duration):
        rec, c, sim = self.rec, self.costs, self.sim
        nf = max(1, int(round(duration / rec.dt)))
        spacing = sim.cfg.NODE_SPACING_CM
        t0 = self.t
        for a in sim.agents:
            i = a.i
            th = self.th[i]
            seq = []                                    # (state, n_frames, kind)
            if i in plan:
                nxt, turn, hit = plan[i]
                if turn:
                    seq.append(("TURN_BLIND", max(1, int(round(c.cmd(turn) / rec.dt))), turn))
                seq.append(("SONAR", max(1, int(round(c.SONAR / rec.dt))), hit))
                if not hit:
                    seq.append(("FOLLOW", max(1, int(round(c.F / rec.dt))), nxt))
            k = 0
            for state, cnt, arg in seq:
                for q in range(1, cnt + 1):
                    if k >= nf:
                        break
                    self.t = t0 + (k + 1) * rec.dt
                    u = _ease(q / cnt)
                    if state == "TURN_BLIND":
                        d = {'L': -90.0, 'R': 90.0, 'U': -180.0}[arg]
                        self._emit(i, a.node, a.node, 0.0, th + math.radians(d) * u, state, None, a)
                    elif state == "SONAR":
                        self._emit(i, a.node, a.node, 0.0, th, state, (spacing - 10.35 if arg else 999.0, arg), a)
                    else:
                        self.odo[i] += spacing / cnt
                        self._emit(i, a.node, arg, u, th, state, None, a)
                    k += 1
                if state == "TURN_BLIND":
                    th += math.radians({'L': -90.0, 'R': 90.0, 'U': -180.0}[arg])
            self.th[i] = th
            end = plan[i][0] if i in plan and not plan[i][2] else a.node
            while k < nf:
                self.t = t0 + (k + 1) * rec.dt
                self._emit(i, end, end, 0.0, th, labels[i], None, a)
                k += 1
        self.t = t0 + nf * rec.dt

    def close(self):
        pass


# =========================================================================== executor
class Agent:
    def __init__(self, i, node, heading):
        self.i, self.node, self.heading = i, node, heading
        self.start = node
        self.goal = None            # mission goal (None in task mode / for a parked AGV)
        self.target = None          # what the UI shows as its destination
        self.legs = []              # [[node, dwell_steps, tag], ...]
        self.final = "stay"
        self.path, self.k = [node], 0
        self.held = self.nopath = False
        self.job = None
        self.label = "IDLE"
        self.moves = self.waits = self.sonar = self.robot_blocks = self.stuck = 0
        self.arrived = None         # step of the first arrival at the goal

    def remaining(self):
        return self.path[self.k:]


class FleetSim:
    """Runs a whole fleet scenario. Mission mode: goals[i] = node or None.
    Task mode: pass tasks=fleet_tasks.TaskManager (pickup -> drop-off jobs).

    obstacles  TRUE static obstacles; AGVs only learn them with their own sonar
    known      obstacles every AGV knows from the start (shelves, walls)
    belief     'shared' = one common map, 'private' = every AGV its own map
    planner    'prioritized' | 'cbs' | 'independent' (no coordination, the
               safety interlock + deadlock recovery do the work)
    mode       'grid' or 'twin' (continuous digital twins, see fleet_twin.py)"""

    STALL_STEPS = 4
    MAX_RECOVER = 5

    def __init__(self, rows, cols, obstacles, starts, goals=None, planner="prioritized",
                 belief="shared", known=(), tasks=None, seed=0, mode="grid", cfg=DEFAULT,
                 noise=None, record=False, max_steps=None, cbs_nodes=20000, cbs_time=1.0, avoid=()):
        self.rows, self.cols, self.cfg = rows, cols, cfg
        self.G = Grid(rows, cols)
        self.known = set(known)
        self.obstacles = set(obstacles) | self.known
        self.agents = []
        for i, s in enumerate(starts):
            node, hd = s if isinstance(s[0], tuple) else (s, grid_nav.N)
            if node in self.obstacles or not (0 <= node[0] < rows and 0 <= node[1] < cols):
                raise ValueError("bad start %s" % (node,))
            self.agents.append(Agent(i, node, hd))
        self.n = len(self.agents)
        if len({a.node for a in self.agents}) != self.n:
            raise ValueError("two AGVs on one start node")
        if planner not in PLANNERS or belief not in BELIEFS:
            raise ValueError("unknown planner / belief mode")
        self.planner, self.belief_mode = planner, belief
        shared = set(self.known)
        self.beliefs = [shared if belief == "shared" else set(self.known) for _ in range(self.n)]
        self.tasks = tasks
        self.avoid = frozenset(avoid)
        for a, g in zip(self.agents, goals or [None] * self.n):
            if g is not None:
                a.goal = a.target = g
                a.legs = [[g, 0, "goal"]]
        self.rng = random.Random(seed * 7919 + 13)
        self.seed = seed
        self.max_steps = max_steps or (60 + 12 * rows * cols)
        self.cbs_nodes, self.cbs_time = cbs_nodes, cbs_time
        self.step = 0
        self.time = 0.0
        self.dirty = True
        self.escalated = self.escalated_forever = False
        self.priority = None
        self.order = list(range(self.n))
        self.res = None
        self.last_planner = planner
        self.status = "RUNNING"
        self.detail = ""
        self.history = [tuple(a.node for a in self.agents)]
        self.collisions = []
        self._seen = {}
        self._no_rescue = set()
        self._recover_streak = 0
        self.m = {"replans": 0, "conflicts": 0, "cbs_nodes": 0, "cbs_fallbacks": 0, "deadlocks": 0,
                  "livelocks": 0, "recoveries": 0, "discovered": 0, "robot_blocks": 0,
                  "interlocks": 0, "plan_ms": 0.0, "denied": 0, "held_steps": 0, "rescues": 0}
        if mode == "twin":
            import fleet_twin
            self.backend = fleet_twin.TwinBackend(self, noise, seed, record)
        else:
            self.backend = GridBackend(self, record)
        self.mode = mode
        self.rec = self.backend.rec
        self.on_step = None

    # ------------------------------------------------------------ helpers
    def _event(self, kind, data=None):
        if self.rec is not None:
            self.rec.add(kind, data)

    def _ask(self, a):
        legs = [(n, d) for n, d, _ in a.legs]
        if not legs and a.goal is not None and not a.nopath:
            legs = [(a.goal, 0)]
        final = "stay" if (legs and (a.goal is not None or a.final == "stay")) else "park"
        # never park on a node another AGV is heading for (or on a station)
        avoid = set(self.avoid)
        for b in self.agents:
            if b is not a:
                avoid.update(leg[0] for leg in b.legs)
                if b.goal is not None:
                    avoid.add(b.goal)
        return Ask(a.node, legs, final, avoid)

    def pending(self, a):
        """Does this AGV still have somewhere to go?"""
        return bool(a.legs) or (a.goal is not None and not a.nopath and a.node != a.goal)

    def _complete_legs(self):
        for a in self.agents:
            while a.legs and a.node == a.legs[0][0] and a.legs[0][1] <= 0:
                _n, _d, tag = a.legs.pop(0)
                self._recover_streak = 0
                if self.escalated and not self.escalated_forever:
                    self.escalated = False                  # progress: back to the normal planner
                if tag == "goal" and a.arrived is None:
                    a.arrived = self.step
                if self.tasks is not None:
                    self.tasks.on_leg(self, a, tag)

    def _check_reachable(self):
        for a in self.agents:
            node = a.node
            for leg in a.legs:
                if node not in self.G.dist_to(leg[0], self.beliefs[a.i]):
                    self._event("nopath", (a.i, leg[0]))
                    if self.tasks is not None:
                        self.tasks.on_nopath(self, a)
                    else:
                        a.nopath = True
                        a.legs = []
                        a.goal = None
                    self.dirty = True
                    break
                node = leg[0]

    def _finished(self):
        if self.dirty:
            return False
        if any(a.k < len(a.path) - 1 for a in self.agents):
            return False
        if self.tasks is not None:
            return self.tasks.finished(self) and not any(a.legs for a in self.agents)
        return not any(self.pending(a) for a in self.agents)

    # ------------------------------------------------------------ planning
    def _plan(self):
        t0 = time.perf_counter()
        G = self.G
        asks = [self._ask(a) for a in self.agents]
        asks_key = [a.legs for a in asks]
        indep = [plan_agent(G, asks[i], self.beliefs[i]) or [asks[i].start] for i in range(self.n)]
        self.m["conflicts"] += len(find_conflicts(indep))
        info = None
        res = None
        use = self.planner
        if use == "independent" and self.escalated:
            use = "prioritized"
        cbs_failed = False
        if use == "independent":
            paths, info = indep, {"planner": "independent", "held": [], "order": list(range(self.n))}
        elif use == "cbs" and self.n <= CBS_MAX_AGENTS and not self.escalated:
            out = plan_cbs(G, asks, self.beliefs, self.cbs_nodes, self.cbs_time)
            if out is None:
                self.m["cbs_fallbacks"] += 1
                cbs_failed = True
            else:
                paths, info = out
                self.m["cbs_nodes"] += info["nodes"]
        if info is None:
            paths, res, info = plan_prioritized(G, asks, self.beliefs, self.priority, self.rng)
            key = (self.history[-1], tuple(tuple(l) for l in asks_key), sum(len(b) for b in self.beliefs))
            if any(self.pending(self.agents[i]) for i in info["held"]) and key not in self._no_rescue:
                # prioritized is stuck: CBS (optimal), then A* in the joint space
                small = len(G.nodes) ** self.n <= 200000
                out = None
                if not cbs_failed and not small and self.n <= CBS_MAX_AGENTS:
                    out = plan_cbs(G, asks, self.beliefs, self.cbs_nodes, self.cbs_time)
                if out is None:
                    out = plan_joint(G, asks, self.beliefs)
                if out is not None:
                    paths, info = out
                    res = None
                    self.m["rescues"] += 1
                else:
                    self._no_rescue.add(key)            # do not try the same situation again
        if res is None:
            res = Reservations()
            for i, p in enumerate(paths):
                res.add_path(i, p)
        self.res, self.order = res, info["order"]
        self.last_planner = info["planner"]
        for a, p in zip(self.agents, paths):
            a.path, a.k = p, 0
            a.held = a.i in info["held"]
        self.dirty = False
        self.m["replans"] += 1
        self.m["plan_ms"] += (time.perf_counter() - t0) * 1000.0
        if self.rec is not None:
            self._event("plan", {"paths": [tuple(p) for p in paths], "heat": res.heat(),
                                 "planner": info["planner"], "held": tuple(info["held"]),
                                 "order": tuple(self.order), "step": self.step})

    # ------------------------------------------------------------ one step
    def _labels(self, want):
        out = []
        for a in self.agents:
            if a.nopath:
                lab = "NO_PATH"
            elif a.held and self.pending(a):
                lab = "HELD"
            elif a.legs and a.node == a.legs[0][0] and a.legs[0][1] > 0:
                lab = "LOAD" if a.legs[0][2] == "pick" else ("UNLOAD" if a.legs[0][2] == "drop" else "WAIT")
            elif a.i in want or a.k < len(a.path) - 1:
                lab = "WAIT"
            elif a.goal is not None and a.node == a.goal:
                lab = "DONE"
            else:
                lab = "IDLE"
            a.label = lab
            out.append(lab)
        return out

    def _do_step(self):
        agents = self.agents
        occ = {a.node: a.i for a in agents}
        want = {}
        for a in agents:
            if a.k + 1 < len(a.path) and a.path[a.k + 1] != a.node:
                want[a.i] = a.path[a.k + 1]
        coordinated = self.last_planner != "independent"
        acts, waitfor, lost = {}, {}, []
        granted = set()
        for i in self.order:                            # safety interlock, in priority order
            if i not in want:
                continue
            nxt = want[i]
            if nxt in granted:
                lost.append(i)                          # two AGVs want the same empty node
            elif nxt in occ:
                acts[i] = (nxt, False)                  # an AGV stands there: the sonar must say so
                waitfor[i] = occ[nxt]
            else:
                acts[i] = (nxt, True)
                granted.add(nxt)
        at_leg = {a.i for a in agents if a.legs and a.node == a.legs[0][0]}
        labels = self._labels(want)
        results, duration = self.backend.execute(acts, labels)
        moved = set()
        for i, (nxt, allow) in acts.items():
            a, r = agents[i], results[i]
            a.heading = r.heading
            a.sonar += 1
            if r.fault:
                self.status, self.detail = r.fault, "AGV %d: %s" % (i, r.fault)
                continue
            if r.moved:
                a.node = nxt
                a.k += 1
                a.moves += 1
                a.stuck = 0
                moved.add(i)
            elif allow:                                 # a static obstacle nobody knew
                if nxt not in self.beliefs[i]:
                    self.beliefs[i].add(nxt)
                    self.m["discovered"] += 1
                self._event("learn", (i, nxt))
                self._event("belief", self._belief_snapshot())
                self.dirty = True
            else:                                       # another AGV is standing there
                a.robot_blocks += 1
                self.m["robot_blocks"] += 1
                if not r.hit:
                    self.m["interlocks"] += 1           # sonar missed it, the interlock held
                a.stuck += 1
                if coordinated:
                    self.dirty = True
        for i in lost:
            agents[i].stuck += 1
            self.m["denied"] += 1
            if coordinated:
                self.dirty = True
        for a in agents:
            if a.i in want:
                if a.i not in moved and self.pending(a):
                    a.waits += 1
                continue
            if a.k + 1 < len(a.path):
                a.k += 1                                # a planned wait
            if a.i in at_leg and a.legs[0][1] > 0:
                a.legs[0][1] -= 1                       # loading / unloading
            elif self.pending(a):
                a.waits += 1
                if a.held:
                    a.stuck += 1
                    self.m["held_steps"] += 1
        self.step += 1
        self.time += duration
        now = tuple(a.node for a in agents)
        self.collisions += check_history([self.history[-1], now])[0:] if now != self.history[-1] else []
        self.history.append(now)
        if self.collisions and self.status == "RUNNING":
            self.status, self.detail = "COLLISION", str(self.collisions[0])
        return waitfor, moved

    def _belief_snapshot(self):
        if self.belief_mode == "shared":
            return (frozenset(self.beliefs[0]),)
        return tuple(frozenset(b) for b in self.beliefs)

    # ------------------------------------------------------------ deadlock / livelock
    def _detect(self, waitfor, moved):
        """-> None, 'deadlock' (cycle in the wait-for graph, or waiting for an AGV
        that will never move), 'stall' or 'livelock'."""
        agents = self.agents
        if self.last_planner == "independent":
            for i in waitfor:
                seen = [i]
                j = waitfor[i]
                while j is not None and j not in moved:
                    if j in seen:
                        return "deadlock"               # i waits for j waits for ... waits for i
                    seen.append(j)
                    if j not in waitfor:
                        a = agents[j]
                        dwell = a.legs and a.node == a.legs[0][0] and a.legs[0][1] > 0
                        if a.k >= len(a.path) - 1 and not dwell:
                            return "deadlock"           # j is parked for good on my route
                        break
                    j = waitfor[j]
        if any(a.stuck >= self.STALL_STEPS for a in agents):
            return "stall"
        if any(self.pending(a) for a in agents):
            sig = (self.history[-1], tuple((len(a.legs), a.legs[0][1] if a.legs else 0) for a in agents),
                   sum(len(b) for b in self.beliefs))
            self._seen[sig] = self._seen.get(sig, 0) + 1
            if self._seen[sig] >= 4:
                return "livelock"
        return None

    def _recover(self, kind):
        """Recovery ladder: coordinated replanning with a new random priority
        order; a livelock keeps the fleet coordinated for good; after
        MAX_RECOVER recoveries in a row without any progress the run stops."""
        self.m["livelocks" if kind == "livelock" else "deadlocks"] += 1
        self.m["recoveries"] += 1
        self._recover_streak += 1
        self._event("deadlock", (kind, self.step))
        if self._recover_streak > self.MAX_RECOVER:
            self.status = "DEADLOCK"
            self.detail = "%s: no progress after %d recoveries" % (kind, self.MAX_RECOVER)
            return
        self.escalated = True
        if kind == "livelock":
            self.escalated_forever = True
        order = default_order([self._ask(a) for a in self.agents])
        if self._recover_streak > 1:
            self.rng.shuffle(order)
        self.priority = order
        for a in self.agents:
            a.stuck = 0
        self._seen = {}
        self.dirty = True

    # ------------------------------------------------------------ main loop
    def run(self):
        while self.status == "RUNNING":
            self._complete_legs()
            if self.tasks is not None:
                self.tasks.update(self)
            self._check_reachable()
            if self._finished():
                self.status = "OK"
                break
            if self.step >= self.max_steps:
                self.status, self.detail = "TIMEOUT", "step limit %d" % self.max_steps
                break
            if not self.dirty and all(a.k >= len(a.path) - 1 for a in self.agents):
                self.dirty = True                       # plans used up, work left
            if self.dirty:
                self._plan()
                if self.rec is not None:
                    self._labels({})
                    self._event("tick", self.snapshot())
            waitfor, moved = self._do_step()
            if self.rec is not None:
                self._event("tick", self.snapshot())
            if self.on_step:
                self.on_step(self)
            if self.status != "RUNNING":
                break
            kind = self._detect(waitfor, moved)
            if kind:
                self._recover(kind)
        self._complete_legs()
        if self.status == "OK" and (any(a.nopath for a in self.agents) or
                                    (self.tasks is not None and self.tasks.failed())):
            self.status = "PARTIAL"
        self.backend.close()
        if self.rec is not None:
            self.rec.status = self.status
            self._event("tick", self.snapshot())
            self._event("done", self.status)
        return self.result()

    # ------------------------------------------------------------ results
    def snapshot(self):
        """Small dict for the live dashboard."""
        d = {"step": self.step, "time": self.time, "status": self.status,
             "planner": self.last_planner, "paths": [tuple(a.path[a.k:]) for a in self.agents],
             "agents": [(a.label, a.node, a.target, a.moves, a.waits, a.sonar, a.robot_blocks,
                         a.job.id if a.job else None) for a in self.agents]}
        d.update(self.m)
        if self.tasks is not None:
            d["jobs"] = self.tasks.snapshot(self)
        return d

    def result(self):
        r = dict(self.m)
        arr = [a.arrived for a in self.agents if a.arrived is not None]
        r.update(status=self.status, detail=self.detail, steps=self.step, time_s=self.time, n=self.n,
                 collisions=len(self.collisions), moves=sum(a.moves for a in self.agents),
                 waits=sum(a.waits for a in self.agents), sonar=sum(a.sonar for a in self.agents),
                 soc=sum(arr), makespan=max(arr) if arr else 0,
                 arrived=len(arr), nopath=sum(1 for a in self.agents if a.nopath))
        if self.tasks is not None:
            r.update(self.tasks.metrics(self))
        return r


def run_missions(rows, cols, obstacles, starts, goals, **kw):
    """Convenience: build a FleetSim, run it, return (result dict, sim)."""
    sim = FleetSim(rows, cols, obstacles, starts, goals, **kw)
    return sim.run(), sim


if __name__ == "__main__":
    res, sim = run_missions(3, 5, {(0, 2)}, [((1, 0), grid_nav.E), ((1, 4), grid_nav.W)],
                            [(1, 4), (1, 0)], planner="cbs")
    print("head-on on 3x5:", res["status"], "steps", res["steps"], "%.1f s" % res["time_s"],
          "collisions", res["collisions"])
    for t, h in enumerate(sim.history):
        print("  step %2d  %s" % (t, h))
