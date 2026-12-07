# fleet_tasks.py -- the task layer on top of fleet.FleetSim (desktop only).
#
#   Job / TaskManager   a queue of transport jobs (pickup node -> drop-off node),
#                       released over time; an AGV drives to the pickup, loads,
#                       drives to the drop-off, unloads, then parks out of the way
#   allocation          'greedy'    every job (oldest first) takes the nearest free AGV
#                       'hungarian' optimal one-to-one matching of the free AGVs to
#                                   the oldest waiting jobs (own O(n^3) implementation)
#   warehouse()         station layout: shelves, pickup and drop-off stations, homes
#   PRESETS             head-on, crossing, swap, corridor, blocked goal, warehouse
#   metrics             throughput, waiting time, cycle time (the conflict counts
#                       and the makespan come from FleetSim)

import random

import agv_config  # noqa: F401
import grid_nav
import fleet

BIG = 10 ** 6
ALLOCATIONS = ("hungarian", "greedy")


# --------------------------------------------------------------- Hungarian
def hungarian(cost):
    """Minimum-cost assignment. cost[r][c], any shape. Returns {row: col} for
    min(rows, cols) pairs (Kuhn-Munkres with potentials, O(n^3))."""
    if not cost or not cost[0]:
        return {}
    n, m = len(cost), len(cost[0])
    if n > m:
        t = hungarian([[cost[r][c] for r in range(n)] for c in range(m)])
        return {r: c for c, r in t.items()}
    INF = float("inf")
    u, v = [0.0] * (n + 1), [0.0] * (m + 1)
    p, way = [0] * (m + 1), [0] * (m + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [INF] * (m + 1)
        used = [False] * (m + 1)
        while True:
            used[j0] = True
            i0, delta, j1 = p[j0], INF, 0
            for j in range(1, m + 1):
                if not used[j]:
                    cur = cost[i0 - 1][j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j], way[j] = cur, j0
                    if minv[j] < delta:
                        delta, j1 = minv[j], j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    return {p[j] - 1: j - 1 for j in range(1, m + 1) if p[j]}


def allocate_greedy(cost):
    """Jobs in queue order (columns), each takes the nearest AGV still free."""
    out, used = {}, set()
    if not cost:
        return out
    for c in range(len(cost[0])):
        best = None
        for r in range(len(cost)):
            if r not in used and (best is None or cost[r][c] < cost[best][c]):
                best = r
        if best is None:
            break
        used.add(best)
        out[best] = c
    return out


# --------------------------------------------------------------- jobs
class Job:
    def __init__(self, jid, pickup, drop, release=0):
        self.id, self.pickup, self.drop, self.release = jid, pickup, drop, release
        self.state = "WAITING"      # WAITING -> QUEUED -> ASSIGNED -> CARRYING -> DONE | FAILED
        self.agent = None
        self.t_release = self.t_assign = self.t_pick = self.t_done = None


class TaskManager:
    def __init__(self, jobs, allocation="hungarian", homes=None, load_steps=1):
        self.jobs = [Job(k, p, d, r) for k, (p, d, r) in enumerate(jobs)]
        if allocation not in ALLOCATIONS:
            raise ValueError("unknown allocation")
        self.allocation = allocation
        self.homes = list(homes) if homes else None
        self.load_steps = load_steps
        self.sent_home = set()
        self.assign_cost = 0

    # ---- called by FleetSim -------------------------------------------
    def update(self, sim):
        for j in self.jobs:
            if j.state == "WAITING" and j.release <= sim.step:
                j.state, j.t_release = "QUEUED", sim.time
        free = [a for a in sim.agents if a.job is None]
        queue = [j for j in self.jobs if j.state == "QUEUED"]
        if free and queue:
            queue = queue[:len(free)]                       # the oldest jobs
            cost = [[sim.G.dist_to(j.pickup, sim.beliefs[a.i]).get(a.node, BIG) for j in queue] for a in free]
            pairs = hungarian(cost) if self.allocation == "hungarian" else allocate_greedy(cost)
            for r, c in sorted(pairs.items()):
                a, j = free[r], queue[c]
                j.state, j.agent, j.t_assign = "ASSIGNED", a.i, sim.time
                a.job = j
                a.legs = [[j.pickup, self.load_steps, "pick"], [j.drop, self.load_steps, "drop"]]
                a.final, a.target = "park", j.pickup
                self.assign_cost += cost[r][c] if cost[r][c] < BIG else 0
                self.sent_home.discard(a.i)
                sim.dirty = True
        if self.homes and all(j.state in ("DONE", "FAILED") for j in self.jobs):
            for a in sim.agents:
                if a.i not in self.sent_home and a.job is None and not a.legs:
                    self.sent_home.add(a.i)
                    if a.node != self.homes[a.i]:
                        a.legs = [[self.homes[a.i], 0, "home"]]
                        a.final, a.target = "stay", self.homes[a.i]
                        sim.dirty = True

    def on_leg(self, sim, a, tag):
        j = a.job
        if tag == "pick" and j is not None:
            j.state, j.t_pick, a.target = "CARRYING", sim.time, j.drop
        elif tag == "drop" and j is not None:
            j.state, j.t_done = "DONE", sim.time
            a.job, a.target = None, None
        elif tag == "home":
            a.target = None

    def on_nopath(self, sim, a):
        if a.job is not None:
            a.job.state = "FAILED"                          # a station is walled in
            a.job = None
        a.legs, a.target = [], None

    def finished(self, sim):
        return all(j.state in ("DONE", "FAILED") for j in self.jobs) and \
            (not self.homes or len(self.sent_home) == sim.n)

    def failed(self):
        return any(j.state == "FAILED" for j in self.jobs)

    # ---- numbers ------------------------------------------------------
    def snapshot(self, sim):
        return tuple((j.id, j.state, j.agent, j.pickup, j.drop) for j in self.jobs)

    def metrics(self, sim):
        done = [j for j in self.jobs if j.state == "DONE"]
        waits = [j.t_pick - j.t_release for j in done]
        cycles = [j.t_done - j.t_release for j in done]
        t_last = max([j.t_done for j in done], default=0.0)
        mean = lambda v: sum(v) / len(v) if v else 0.0
        return {"jobs": len(self.jobs), "jobs_done": len(done),
                "jobs_failed": sum(1 for j in self.jobs if j.state == "FAILED"),
                "throughput": 60.0 * len(done) / t_last if t_last else 0.0,     # jobs per minute
                "wait_s": mean(waits), "wait_max_s": max(waits, default=0.0),
                "cycle_s": mean(cycles), "jobs_time_s": t_last, "assign_cost": self.assign_cost}


# --------------------------------------------------------------- scenarios
class Scenario:
    """Everything that defines a fleet scenario; build() makes a fresh FleetSim."""

    def __init__(self, name, rows, cols, starts, goals=None, hidden=(), known=(), jobs=None,
                 homes=None, pickups=(), drops=(), note=""):
        self.name, self.rows, self.cols = name, rows, cols
        self.starts, self.goals = list(starts), goals
        self.hidden, self.known = set(hidden), set(known)
        self.jobs, self.homes = jobs, homes
        self.pickups, self.drops = tuple(pickups), tuple(drops)
        self.note = note

    @property
    def n(self):
        return len(self.starts)

    def build(self, planner="prioritized", belief="shared", allocation="hungarian", mode="grid",
              seed=0, record=False, noise=None, **kw):
        tasks = None
        if self.jobs is not None:
            tasks = TaskManager(self.jobs, allocation, self.homes)
        return fleet.FleetSim(self.rows, self.cols, self.hidden, self.starts, self.goals, planner=planner,
                              belief=belief, known=self.known, tasks=tasks, seed=seed, mode=mode,
                              noise=noise, record=record, avoid=set(self.pickups) | set(self.drops), **kw)


N, E, S, W = grid_nav.N, grid_nav.E, grid_nav.S, grid_nav.W


def head_on(n=2, seed=0):
    return Scenario("head-on", 3, 5, [((1, 0), E), ((1, 4), W)], [(1, 4), (1, 0)], hidden={(0, 2)},
                    note="two AGVs meet on one line; one has to step aside (one side is blocked by an unknown box)")


def crossing(n=4, seed=0):
    s = [((2, 0), E), ((0, 2), S), ((2, 4), W), ((4, 2), N)]
    g = [(2, 4), (4, 2), (2, 0), (0, 2)]
    n = max(2, min(4, n or 4))
    return Scenario("crossing", 5, 5, s[:n], g[:n],
                    note="up to four AGVs want the centre node at the same step")


def swap(n=2, seed=0):
    return Scenario("swap", 3, 3, [((1, 0), E), ((1, 1), W)], [(1, 1), (1, 0)], hidden={(2, 0)},
                    note="two neighbours exchange nodes; a direct swap is forbidden")


def corridor(n=2, seed=0):
    walls = {(1, c) for c in range(7) if c != 3}
    return Scenario("corridor", 2, 7, [((0, 0), E), ((0, 6), W)], [(0, 6), (0, 0)], known=walls,
                    note="a one-lane corridor with a single passing bay at (1,3)")


def blocked_goal(n=3, seed=0):
    return Scenario("blocked goal", 3, 4, [((0, 0), S), ((2, 3), N), ((0, 3), W)], [(2, 3), None, (2, 0)],
                    hidden={(1, 1)},
                    note="AGV 2 is parked on the goal of AGV 1 and has to make room")


def warehouse(n=4, seed=0, rows=7, cols=9, n_jobs=12, every=2, hidden=2):
    """Shelves in the middle, pickup stations on the west side, drop-off
    stations on the east side, homes on the south row. `hidden` unknown boxes
    stand in the aisles (never on a station or a home, never cutting a station off)."""
    n = max(2, min(6, n or 4))
    rng = random.Random(seed * 9973 + 5)
    shelves = {(r, c) for r in range(2, rows - 2, 2) for c in range(2, cols - 2) if c != cols // 2}
    pickups = [(r, 0) for r in range(1, rows - 1, 2)]
    drops = [(r, cols - 1) for r in range(1, rows - 1, 2)]
    first = (cols - n) // 2
    homes = [(rows - 1, first + k) for k in range(n)]
    keep = set(pickups) | set(drops) | set(homes) | shelves
    aisle = [(r, c) for r in range(rows) for c in range(cols) if (r, c) not in keep and r != rows - 2]
    G = fleet.Grid(rows, cols)
    boxes = set()
    for _ in range(200):
        boxes = set(rng.sample(aisle, hidden)) if hidden else set()
        blocked = shelves | boxes
        d = G.dist_to(homes[0], blocked)
        if all(x in d for x in pickups + drops + homes):
            break
    jobs = [(rng.choice(pickups), rng.choice(drops), k * every) for k in range(n_jobs)]
    return Scenario("small warehouse", rows, cols, [(h, N) for h in homes], None, hidden=boxes,
                    known=shelves, jobs=jobs, homes=homes, pickups=pickups, drops=drops,
                    note="%d AGVs, %d jobs: pickup (west) -> drop-off (east), shelves known, %d boxes unknown"
                         % (n, n_jobs, len(boxes)))


def random_scenario(seed, max_side=8, max_agents=6):
    """Random stress scenario: random grid, 2..6 AGVs, up to 25 % obstacles (a
    third of them known in advance), either missions (some AGVs without a goal)
    or a job queue with random stations."""
    rng = random.Random(seed * 2654435761 % (2 ** 31))
    rows, cols = rng.randint(3, max_side), rng.randint(3, max_side)
    n = rng.randint(2, max(2, min(max_agents, rows * cols // 3)))
    nodes = [(r, c) for r in range(rows) for c in range(cols)]
    rng.shuffle(nodes)
    starts = [(s, rng.randrange(4)) for s in nodes[:n]]
    obs = nodes[n:n + int(rng.uniform(0.0, 0.25) * rows * cols)]
    known = set(obs[:len(obs) // 3])
    hidden = set(obs) - known
    free = [x for x in nodes if x not in hidden and x not in known]
    if seed % 3 == 2:
        jobs = [(rng.choice(free), rng.choice(free), rng.randrange(0, 3 * n)) for _ in range(2 * n)]
        jobs = sorted([j for j in jobs if j[0] != j[1]], key=lambda j: j[2])
        return Scenario("random jobs", rows, cols, starts, None, hidden, known, jobs,
                        homes=[s for s, _ in starts])
    goals = [g if rng.random() < 0.85 else None for g in rng.sample(free, n)]
    return Scenario("random missions", rows, cols, starts, goals, hidden, known)


PRESETS = (("head-on", head_on), ("crossing", crossing), ("swap", swap), ("corridor", corridor),
           ("blocked goal", blocked_goal), ("small warehouse", warehouse))
PRESET = dict(PRESETS)


def run_preset(name, n=None, seed=0, **kw):
    sc = PRESET[name](n, seed)
    sim = sc.build(seed=seed, **kw)
    return sim.run(), sim


if __name__ == "__main__":
    for name, _f in PRESETS:
        for pl in fleet.PLANNERS:
            r, sim = run_preset(name, planner=pl)
            extra = ""
            if "jobs" in r:
                extra = "  jobs %d/%d  %.2f jobs/min  wait %.1f s" % (r["jobs_done"], r["jobs"], r["throughput"], r["wait_s"])
            print("%-16s %-12s %-8s steps %3d  %6.1f s  collisions %d  deadlocks %d  conflicts %d%s" % (
                name, pl, r["status"], r["steps"], r["time_s"], r["collisions"], r["deadlocks"], r["conflicts"], extra))
