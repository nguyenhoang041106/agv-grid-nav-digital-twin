# planners.py -- four planners behind one interface (desktop only).
#
#   BFS         baseline, same search and tie-breaks as grid_nav.bfs; replans at
#               every node exactly like grid_nav.navigate
#   AStar       A* with Manhattan heuristic, replans only when the belief changes
#   DStarLite   incremental replanning (Koenig & Likhachev): searches from the goal
#               once, then only repairs what a new obstacle touched
#   TimePlanner minimises mission TIME, not hops: state = (node, heading), costs
#               of F / 90 deg / 180 deg / sonar check MEASURED on the digital twin
#
# Common interface:
#   p = make_planner(name, rows, cols, goal)
#   p.set_blocked(node, True/False)     tell it what the robot believes
#   path = p.plan(node, heading)        node path (start..goal) or None
#   p.expanded, p.frontier, p.g         last search, for the UI overlay
#   p.n_plans, p.n_expanded, p.runtime  totals for the experiments
#
# navigate(planner, ...) is grid_nav.navigate with the planner swapped in:
# plan -> turn -> ONE blocked_ahead() -> drive or mark blocked.
# grid_nav.py itself is not modified.

import heapq
import math
import time

import agv_config
import grid_nav

INF = float("inf")
_STEP = ((-1, 0), (0, 1), (1, 0), (0, -1))          # N, E, S, W like grid_nav


# --------------------------------------------------------------- measured costs
class Costs:
    """Seconds for one robot action."""

    def __init__(self, F, T90, T180, SONAR):
        self.F, self.T90, self.T180, self.SONAR = F, T90, T180, SONAR

    def turn(self, have, want):
        k = (want - have) % 4
        return 0.0 if k == 0 else (self.T180 if k == 2 else self.T90)

    def cmd(self, c):
        return {'F': self.F, 'L': self.T90, 'R': self.T90, 'U': self.T180}[c]

    def as_dict(self):
        return {"F": self.F, "T90": self.T90, "T180": self.T180, "SONAR": self.SONAR}

    def __repr__(self):
        return "Costs(F=%.3f, T90=%.3f, T180=%.3f, SONAR=%.3f)" % (self.F, self.T90, self.T180, self.SONAR)


_cost_cache = {}


def measure_costs(cfg=agv_config.DEFAULT):
    """Run the primitives on a noise-free twin and time them (cached per config)."""
    key = repr(cfg)
    if key in _cost_cache:
        return _cost_cache[key]
    import twin
    from node_layer import NodeLayer

    def timed(node, heading, cmds):
        t = twin.Twin(cfg, twin.Arena(cfg, 5, 5), node, heading)
        lay = NodeLayer(t, cfg, node, heading)
        out = []
        for c in cmds:
            t0 = t.now_ms()
            lay.blocked_ahead() if c == 'S' else lay.do(c)
            out.append((t.now_ms() - t0) / 1000.0)
        return out

    f = timed((2, 0), grid_nav.E, "FFFF") + timed((0, 2), grid_nav.S, "FFFF")
    t90 = timed((2, 2), grid_nav.N, "LLLL") + timed((2, 2), grid_nav.N, "RRRR")
    t180 = timed((2, 2), grid_nav.N, "UU") + timed((2, 2), grid_nav.E, "UU")
    s = timed((2, 2), grid_nav.N, "SSS")
    mean = lambda v: sum(v) / len(v)
    c = Costs(mean(f), mean(t90), mean(t180), mean(s))
    _cost_cache[key] = c
    return c


UNIT = Costs(1.0, 0.0, 0.0, 0.0)        # "count hops" cost model


# --------------------------------------------------------------- base class
class Planner:
    name = "?"
    replan_every_step = False
    g_meaning = "steps from the robot"

    def __init__(self, rows, cols, goal, costs=None):
        self.rows, self.cols, self.goal = rows, cols, goal
        self.costs = costs
        self.blocked = set()
        self.expanded = []          # nodes in the order the last search expanded them
        self.frontier = []          # nodes still open when the last search stopped
        self.g = {}                 # node -> cost shown in the overlay
        self.n_plans = 0
        self.n_expanded = 0
        self.runtime = 0.0

    def ok(self, n):
        return 0 <= n[0] < self.rows and 0 <= n[1] < self.cols and n not in self.blocked

    def set_blocked(self, node, flag=True):
        if flag:
            self.blocked.add(node)
        else:
            self.blocked.discard(node)

    def plan(self, node, heading):
        t0 = time.perf_counter()
        path = self._search(node, heading)
        self.runtime += time.perf_counter() - t0
        self.n_plans += 1
        self.n_expanded += len(self.expanded)
        return path

    def _search(self, node, heading):
        raise NotImplementedError


def _nbr(node, h):
    d = _STEP[h]
    return (node[0] + d[0], node[1] + d[1])


def _walk_back(parent, goal, start):
    path = [goal]
    while path[-1] != start:
        path.append(parent[path[-1]])
    path.reverse()
    return path


# --------------------------------------------------------------- BFS
class BFS(Planner):
    name = "BFS"
    replan_every_step = True        # grid_nav.navigate plans again at every node

    def _search(self, start, heading):
        self.expanded, self.frontier, self.g = [], [], {}
        if self.goal in self.blocked:
            return None
        parent = {start: None}
        g = {start: 0}
        queue = [start]
        i = 0
        while i < len(queue):
            node = queue[i]
            i += 1
            if node == self.goal:
                break
            self.expanded.append(node)
            for k in (0, 1, 3, 2):                  # straight, right, left, back
                nxt = _nbr(node, (heading + k) % 4)
                if self.ok(nxt) and nxt not in parent:
                    parent[nxt] = node
                    g[nxt] = g[node] + 1
                    queue.append(nxt)
        self.g = g
        self.frontier = queue[i:]
        if self.goal not in parent:
            return None
        return _walk_back(parent, self.goal, start)


# --------------------------------------------------------------- A*
class AStar(Planner):
    name = "A*"

    def _search(self, start, heading):
        self.expanded, self.frontier, self.g = [], [], {}
        goal = self.goal
        if goal in self.blocked:
            return None
        h = lambda n: abs(n[0] - goal[0]) + abs(n[1] - goal[1])
        g = {start: 0}
        parent = {start: None}
        closed = set()
        heap = [(h(start), 0, 0, start)]            # (f, -g, counter, node): deeper first
        cnt = 0
        found = False
        while heap:
            _, _, _, node = heapq.heappop(heap)
            if node in closed:
                continue
            if node == goal:
                found = True
                break
            closed.add(node)
            self.expanded.append(node)
            for k in (0, 1, 3, 2):
                nxt = _nbr(node, (heading + k) % 4)
                if self.ok(nxt) and g[node] + 1 < g.get(nxt, INF):
                    g[nxt] = g[node] + 1
                    parent[nxt] = node
                    cnt += 1
                    heapq.heappush(heap, (g[nxt] + h(nxt), -g[nxt], cnt, nxt))
        self.g = g
        self.frontier = list({e[3] for e in heap if e[3] not in closed})
        return _walk_back(parent, goal, start) if found else None


# --------------------------------------------------------------- time-weighted
class TimePlanner(Planner):
    name = "TIME"
    g_meaning = "seconds from the robot"

    def __init__(self, rows, cols, goal, costs=None, sonar=True):
        Planner.__init__(self, rows, cols, goal, costs or measure_costs())
        self.sonar = sonar                          # False: known map, no check per hop
        self.targets = None                         # optional set of goals (exploration)

    def _search(self, start, heading):
        self.expanded, self.frontier, self.g = [], [], {}
        c = self.costs
        hop = c.F + (c.SONAR if self.sonar else 0.0)
        goals = self.targets if self.targets is not None else {self.goal}
        if not goals or all(t in self.blocked for t in goals):
            return None
        single = self.goal if self.targets is None else None

        def h(n):
            if single is None:
                return 0.0
            dr, dc = abs(n[0] - single[0]), abs(n[1] - single[1])
            return (dr + dc) * hop + (c.T90 if dr and dc else 0.0)

        s0 = (start, heading)
        g = {s0: 0.0}
        parent = {s0: None}
        seen = set()
        heap = [(h(start), 0, s0)]
        cnt = 0
        end = None
        while heap:
            f, _, s = heapq.heappop(heap)
            node, hd = s
            if f > g[s] + h(node) + 1e-9:
                continue                            # stale entry
            if node in goals:
                end = s
                break
            if node not in seen:
                seen.add(node)
                self.expanded.append(node)
            for d in (hd, (hd + 1) % 4, (hd + 3) % 4, (hd + 2) % 4):
                nxt = _nbr(node, d)
                if not self.ok(nxt):
                    continue
                ng = g[s] + c.turn(hd, d) + hop
                s2 = (nxt, d)
                if ng < g.get(s2, INF) - 1e-12:
                    g[s2] = ng
                    parent[s2] = s
                    cnt += 1
                    heapq.heappush(heap, (ng + h(nxt), cnt, s2))
        for (n, _), v in g.items():
            if v < self.g.get(n, INF):
                self.g[n] = v
        self.frontier = list({e[2][0] for e in heap if e[2][0] not in seen})
        if end is None:
            return None
        self.last_cost = g[end]
        path = []
        s = end
        while s is not None:
            path.append(s[0])
            s = parent[s]
        path.reverse()
        return path


# --------------------------------------------------------------- D* Lite
class DStarLite(Planner):
    name = "D* Lite"
    g_meaning = "steps to the goal"

    def __init__(self, rows, cols, goal, costs=None):
        Planner.__init__(self, rows, cols, goal, costs)
        self._g = {}
        self._rhs = {goal: 0}
        self._km = 0
        self._heap = []
        self._in = {}               # node -> its current key in the queue
        self._cnt = 0
        self._start = None
        self._last = None
        self._pending = []
        self._first = True

    # edge cost 1 between free neighbours, infinite if either end is blocked
    def _succ(self, u):
        for d in _STEP:
            v = (u[0] + d[0], u[1] + d[1])
            if 0 <= v[0] < self.rows and 0 <= v[1] < self.cols:
                yield v

    def _key(self, s):
        m = min(self._g.get(s, INF), self._rhs.get(s, INF))
        return (m + abs(s[0] - self._start[0]) + abs(s[1] - self._start[1]) + self._km, m)

    def _push(self, u):
        k = self._key(u)
        self._in[u] = k
        self._cnt += 1
        heapq.heappush(self._heap, (k, self._cnt, u))

    def _top(self):
        while self._heap:
            k, _, u = self._heap[0]
            if self._in.get(u) == k:
                return k, u
            heapq.heappop(self._heap)               # stale entry
        return (INF, INF), None

    def _update(self, u):
        if u != self.goal:
            best = INF
            if u not in self.blocked:
                for v in self._succ(u):
                    if v not in self.blocked:
                        best = min(best, 1 + self._g.get(v, INF))
            self._rhs[u] = best
        self._in.pop(u, None)
        if self._g.get(u, INF) != self._rhs.get(u, INF):
            self._push(u)

    def _compute(self):
        s = self._start
        while True:
            k_old, u = self._top()
            if u is None or not (k_old < self._key(s) or self._rhs.get(s, INF) != self._g.get(s, INF)):
                break
            heapq.heappop(self._heap)
            self._in.pop(u, None)
            k_new = self._key(u)
            self.expanded.append(u)
            if k_old < k_new:
                self._push(u)
            elif self._g.get(u, INF) > self._rhs.get(u, INF):
                self._g[u] = self._rhs[u]
                for v in self._succ(u):
                    self._update(v)
            else:
                self._g[u] = INF
                self._update(u)
                for v in self._succ(u):
                    self._update(v)

    def set_blocked(self, node, flag=True):
        if (node in self.blocked) != flag:
            Planner.set_blocked(self, node, flag)
            self._pending.append(node)

    def _search(self, start, heading):
        self.expanded = []
        self._start = start
        if self._first:
            self._first = False
            self._last = start
            self._pending = []
            self._push(self.goal)
        elif self._pending:
            self._km += abs(self._last[0] - start[0]) + abs(self._last[1] - start[1])
            self._last = start
            for u in self._pending:
                self._update(u)
                for v in self._succ(u):
                    self._update(v)
            self._pending = []
        self._compute()
        self.g = {n: v for n, v in self._g.items() if v < INF}
        self.frontier = [u for u in self._in if u not in self.blocked]
        if self._g.get(start, INF) == INF:
            return None
        path = [start]
        node, hd = start, heading
        while node != self.goal:
            best, pick = INF, None
            for k in (0, 1, 3, 2):                  # prefer straight on ties
                d = (hd + k) % 4
                v = _nbr(node, d)
                if self.ok(v) and self._g.get(v, INF) < best:
                    best, pick = self._g[v], (v, d)
            if pick is None or len(path) > self.rows * self.cols:
                return None
            node, hd = pick
            path.append(node)
        return path


PLANNERS = {"bfs": BFS, "astar": AStar, "dstar": DStarLite, "time": TimePlanner}
LABELS = {"bfs": "BFS", "astar": "A*", "dstar": "D* Lite", "time": "TIME"}


def make_planner(name, rows=None, cols=None, goal=None, costs=None):
    rows = rows or grid_nav.ROWS
    cols = cols or grid_nav.COLS
    return PLANNERS[name](rows, cols, goal, costs)


# --------------------------------------------------------------- navigation
def navigate(planner, node, heading, goal, do, blocked_ahead, blocked=None, on_plan=None):
    """grid_nav.navigate with `planner` doing the planning.
    Returns (ARRIVED | NO_PATH, node, heading); `blocked` is filled in."""
    if blocked is None:
        blocked = set()
    for b in blocked:
        planner.set_blocked(b, True)
    path = None
    while node != goal:
        if path is None or planner.replan_every_step:
            path = planner.plan(node, heading)
            if on_plan:
                on_plan(planner, path)
            if path is None:
                return grid_nav.NO_PATH, node, heading
        nxt = path[1]
        want = grid_nav.heading_of(node, nxt)
        t = grid_nav.turn_cmd(heading, want)
        if t:
            do(t)
            heading = want
        if blocked_ahead():
            blocked.add(nxt)
            planner.set_blocked(nxt, True)
            path = None                             # belief changed -> replan
        else:
            do('F')
            node = nxt
            path = path[1:]
    return grid_nav.ARRIVED, node, heading


def _variant(name):
    def nav(node, heading, goal, do, blocked_ahead, blocked, rows=None, cols=None, costs=None):
        return navigate(make_planner(name, rows, cols, goal, costs),
                        node, heading, goal, do, blocked_ahead, blocked)
    nav.__name__ = "navigate_" + name
    nav.__doc__ = "Drop-in for grid_nav.navigate using the %s planner." % LABELS[name]
    return nav


navigate_bfs = _variant("bfs")
navigate_astar = _variant("astar")
navigate_dstar = _variant("dstar")
navigate_time = _variant("time")

if __name__ == "__main__":
    print("measured on the twin:", measure_costs())
