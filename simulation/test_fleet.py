# test_fleet.py -- tests for the fleet layer (fleet.py, fleet_twin.py, fleet_tasks.py, fleet_ui.py).
#
#   python simulation/test_fleet.py              everything (about 1 minute)
#   python simulation/test_fleet.py --quick      200 stress scenarios instead of 1000
#
# The safety verdict never comes from the planner: check_history() looks at the
# positions that were really executed, and the twin has its own body-vs-body check.

import heapq
import itertools
import os
import random
import sys
import time

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import agv_config  # noqa: F401
import grid_nav
import fleet
import fleet_tasks
from fleet import Ask, Grid, Reservations

N, E, S, W = grid_nav.N, grid_nav.E, grid_nav.S, grid_nav.W
QUICK = "--quick" in sys.argv
results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print("%s  %s%s" % ("PASS" if cond else "FAIL", name, ("   " + detail) if detail else ""))


def at_goals(sim):
    return all(a.goal is None or a.node == a.goal for a in sim.agents)


# ----------------------------------------------------------------- reservation table
def test_reservations():
    r = Reservations()
    r.add_path(0, [(0, 0), (0, 1), (0, 2)])            # agent 0 drives east, parks on (0,2)
    check("reservation: vertex conflict refused", not r.can_move((1, 1), (0, 1), 0, 1))
    check("reservation: swap refused", not r.can_move((0, 1), (0, 0), 0, 1))
    check("reservation: following refused (node left in the same step)", not r.can_move((1, 0), (0, 0), 0, 1))
    check("reservation: entering one step later is fine", r.can_move((1, 0), (0, 0), 1, 1))
    check("reservation: nobody may be followed into", not r.can_move((0, 1), (1, 1), 0, 1))
    check("reservation: parked node stays taken", r.taken((0, 2), 50, 1) and not r.free_after((0, 2), 99, 1))
    check("reservation: own reservations are ignored", r.can_move((0, 0), (0, 1), 0, 0))
    G = Grid(2, 4)
    walls = {(1, 0), (1, 1), (1, 2)}
    r = Reservations()
    r.claim(1, (0, 0), 0)
    r.add_path(0, [(0, 3), (0, 3), (0, 3), (1, 3)])    # leaves (0,3) in step 3
    p = fleet.plan_agent(G, Ask((0, 0), [((0, 3), 0)], "stay"), walls, r, 1)
    check("space-time A*: enters a node one full step after it was left", p is not None and p.index((0, 3)) == 4, str(p))


def test_checker():
    f = fleet.find_conflicts
    check("find_conflicts: vertex", any(c[0] == "vertex" for c in f([[(0, 0), (0, 1)], [(0, 2), (0, 1)]])))
    check("find_conflicts: swap = two follow conflicts",
          sum(1 for c in f([[(0, 0), (0, 1)], [(0, 1), (0, 0)]]) if c[0] == "follow") == 2)
    check("find_conflicts: following", any(c[0] == "follow" for c in f([[(0, 0), (0, 1)], [(0, 1), (0, 2)]])))
    check("find_conflicts: clean plan", f([[(0, 0), (0, 1)], [(1, 0), (1, 1)]]) == [])
    h = fleet.check_history
    check("check_history: vertex", [c[0] for c in h([((0, 0), (0, 2)), ((0, 1), (0, 1))])] == ["vertex"])
    check("check_history: swap", {c[0] for c in h([((0, 0), (0, 1)), ((0, 1), (0, 0))])} == {"swap"})
    check("check_history: following", [c[0] for c in h([((0, 0), (0, 1)), ((0, 1), (0, 2))])] == ["following"])
    check("check_history: clean", h([((0, 0), (0, 2)), ((0, 1), (0, 3))]) == [])


# ----------------------------------------------------------------- classic cases
def test_classics():
    for name in ("head-on", "crossing", "swap", "corridor", "blocked goal"):
        for pl in fleet.PLANNERS:
            for bel in fleet.BELIEFS:
                r, sim = fleet_tasks.run_preset(name, planner=pl, belief=bel)
                ok = r["status"] == "OK" and at_goals(sim) and not fleet.check_history(sim.history) \
                    and r["collisions"] == 0
                check("classic %-12s %-11s %-7s" % (name, pl, bel), ok,
                      "%d steps, %.1f s, deadlocks %d" % (r["steps"], r["time_s"], r["deadlocks"]))


def soc_optimum(rows, cols, obs, starts, goals):
    """Exact minimum sum of costs by Dijkstra in the joint space (2-3 agents)."""
    G = Grid(rows, cols)
    n = len(starts)
    s0 = (tuple(starts), (False,) * n)
    best = {s0: 0}
    heap = [(0, s0)]
    while heap:
        g, st = heapq.heappop(heap)
        if g > best[st]:
            continue
        pos, done = st
        if all(done):
            return g
        opts = []
        for i in range(n):
            if done[i]:
                opts.append([(pos[i], True)])
                continue
            o = [(v, False) for v in [pos[i]] + G.nbrs(pos[i]) if v not in obs]
            if pos[i] == goals[i]:
                o.append((pos[i], True))                # park for good, costs nothing more
            opts.append(o)
        for combo in itertools.product(*opts):
            nx = tuple(c[0] for c in combo)
            if len(set(nx)) < n or any(nx[i] != pos[i] and nx[i] in pos for i in range(n)):
                continue
            nd = tuple(c[1] for c in combo)
            ns = (nx, nd)
            ng = g + sum(1 for i in range(n) if not nd[i])
            if ng < best.get(ns, 1 << 30):
                best[ns] = ng
                heapq.heappush(heap, (ng, ns))
    return None


def test_cbs_optimal():
    rng = random.Random(5)
    same = total = 0
    for _ in range(60):
        rows, cols = rng.choice(((3, 3), (3, 4), (4, 4)))
        n = rng.choice((2, 2, 3))
        nodes = [(r, c) for r in range(rows) for c in range(cols)]
        rng.shuffle(nodes)
        obs = set(nodes[:rng.randint(0, 3)])
        free = nodes[len(obs):]
        starts, goals = free[:n], rng.sample(free, n)
        G = Grid(rows, cols)
        asks = [Ask(s, [(g, 0)], "stay") for s, g in zip(starts, goals)]
        out = fleet.plan_cbs(G, asks, [obs] * n, 200000, 20.0)
        opt = soc_optimum(rows, cols, obs, starts, goals)
        if opt is None:
            ok = out is None
        else:
            ok = out is not None and out[1]["cost"] == opt and not fleet.find_conflicts(out[0])
        total += 1
        same += ok
    check("CBS = exact joint-space optimum on %d random instances" % total, same == total, "%d / %d" % (same, total))
    worse = 0
    for seed in range(40):
        sc = fleet_tasks.random_scenario(seed * 3, 5, 3)          # mission scenarios
        G = Grid(sc.rows, sc.cols)
        blocked = sc.hidden | sc.known
        asks = [Ask(s, [(g, 0)] if g else [], "stay" if g else "park") for (s, _), g in zip(sc.starts, sc.goals)]
        if any(g and s not in G.dist_to(g, blocked) for (s, _), g in zip(sc.starts, sc.goals)):
            continue
        c = fleet.plan_cbs(G, asks, [blocked] * sc.n, 100000, 10.0)
        p, _res, info = fleet.plan_prioritized(G, asks, [blocked] * sc.n)
        if c and not info["held"] and c[1]["cost"] > sum(len(x) - 1 for x in p):
            worse += 1
    check("CBS sum of costs is never above prioritized", worse == 0)


# ----------------------------------------------------------------- beliefs
def test_beliefs():
    sc = fleet_tasks.Scenario("b", 4, 4, [((0, 0), S), ((0, 3), S)], [(3, 0), (3, 3)], hidden={(1, 0), (2, 3), (1, 3)})
    sim = sc.build(belief="private")
    r = sim.run()
    b0, b1 = sim.beliefs
    check("private beliefs: each AGV only knows what its own sonar saw",
          r["status"] == "OK" and b0 is not b1 and (1, 0) in b0 and (1, 0) not in b1 and (1, 3) in b1 and (1, 3) not in b0,
          "AGV0 %s  AGV1 %s" % (sorted(b0), sorted(b1)))
    sim = sc.build(belief="shared")
    r = sim.run()
    check("shared belief: one common map", sim.beliefs[0] is sim.beliefs[1] and {(1, 0), (1, 3)} <= sim.beliefs[0])
    check("beliefs only contain true obstacles (perfect grid sonar)", sim.beliefs[0] <= sim.obstacles)
    sc = fleet_tasks.Scenario("np", 3, 4, [((0, 0), S), ((0, 3), S)], [(2, 3), (2, 0)], hidden={(1, 3), (2, 2)})
    r, sim = sc.build().run(), None
    check("walled-in goal -> that AGV reports NO_PATH, the other one arrives",
          r["status"] == "PARTIAL" and r["nopath"] == 1 and r["arrived"] == 1 and r["collisions"] == 0, str(r["status"]))


# ----------------------------------------------------------------- deadlock / livelock
def test_deadlock():
    r, sim = fleet_tasks.run_preset("corridor", planner="independent")
    check("independent AGVs in the corridor: deadlock detected and recovered",
          r["deadlocks"] >= 1 and r["recoveries"] >= 1 and r["status"] == "OK" and at_goals(sim),
          "deadlocks %d, recoveries %d" % (r["deadlocks"], r["recoveries"]))
    for pl in fleet.PLANNERS:
        sc = fleet_tasks.Scenario("dead", 1, 4, [((0, 0), E), ((0, 3), W)], [(0, 3), (0, 0)])
        sim = sc.build(planner=pl)
        r = sim.run()
        check("corridor without a bay (%s): ends as DEADLOCK, no collision" % pl,
              r["status"] == "DEADLOCK" and r["collisions"] == 0 and not fleet.check_history(sim.history)
              and r["steps"] < 80, "%d steps, %d recoveries" % (r["steps"], r["recoveries"]))
    sc = fleet_tasks.Scenario("live", 3, 3, [((0, 0), E), ((2, 2), W)], [(2, 2), (0, 0)])
    sim = sc.build()
    kinds = [sim._detect({}, set()) for _ in range(4)]
    check("livelock detector: the same fleet state 4 times with work left", kinds == [None, None, None, "livelock"], str(kinds))
    sim._recover("livelock")
    check("livelock recovery keeps the fleet coordinated", sim.escalated_forever and sim.m["livelocks"] == 1)
    # the joint-space rescue: an AGV in a dead-end pocket behind another one
    r, sim = fleet.run_missions(3, 4, set(), [((2, 2), N), ((2, 0), E), ((0, 1), N), ((2, 1), W)],
                                [(2, 2), (2, 1), (0, 1), (2, 0)], known={(1, 0)}, planner="prioritized")
    check("pocket swap (needs a third AGV to step aside) is solved by the rescue planner",
          r["status"] == "OK" and at_goals(sim) and r["rescues"] >= 1 and r["collisions"] == 0,
          "rescues %d, %d steps" % (r["rescues"], r["steps"]))


# ----------------------------------------------------------------- task layer
def test_tasks():
    rng = random.Random(1)
    ok = True
    for _ in range(300):
        n, m = rng.randint(1, 6), rng.randint(1, 6)
        cost = [[rng.randint(0, 20) for _ in range(m)] for _ in range(n)]
        got = fleet_tasks.hungarian(cost)
        k = min(n, m)
        if n <= m:
            best = min(sum(cost[r][c] for r, c in enumerate(p)) for p in itertools.permutations(range(m), n))
        else:
            best = min(sum(cost[r][c] for c, r in enumerate(p)) for p in itertools.permutations(range(n), m))
        val = sum(cost[r][c] for r, c in got.items())
        gre = fleet_tasks.allocate_greedy(cost)
        ok &= len(got) == k and len(set(got.values())) == k and val == best
        ok &= val <= sum(cost[r][c] for r, c in gre.items()) or len(gre) < k
    check("Hungarian = brute-force optimum on 300 random matrices (and <= greedy)", ok)
    try:
        from scipy.optimize import linear_sum_assignment
        import numpy as np
        ok = True
        for _ in range(100):
            c = [[rng.randint(0, 50) for _ in range(rng.randint(1, 7))] for _ in range(rng.randint(1, 7))]
            m = len(min(c, key=len))
            c = [row[:m] for row in c]
            rr, cc = linear_sum_assignment(np.array(c))
            ok &= sum(c[r][k] for r, k in fleet_tasks.hungarian(c).items()) == int(np.array(c)[rr, cc].sum())
        check("Hungarian agrees with scipy.optimize.linear_sum_assignment", ok)
    except ImportError:
        print("SKIP  scipy not installed")
    for alloc in fleet_tasks.ALLOCATIONS:
        for n in (2, 4, 6):
            r, sim = fleet_tasks.run_preset("small warehouse", n=n, allocation=alloc, seed=3)
            jobs = sim.tasks.jobs
            ok = r["status"] == "OK" and r["jobs_done"] == 12 and r["collisions"] == 0 \
                and all(j.t_release <= j.t_assign <= j.t_pick < j.t_done for j in jobs) \
                and all(a.node == h for a, h in zip(sim.agents, sim.tasks.homes)) and r["throughput"] > 0
            check("warehouse %d AGVs, %-9s: 12/12 jobs, all AGVs back home" % (n, alloc), ok,
                  "%.2f jobs/min, wait %.1f s, makespan %.0f s" % (r["throughput"], r["wait_s"], r["time_s"]))
    a, _ = fleet_tasks.run_preset("small warehouse", n=4, seed=3)
    b, _ = fleet_tasks.run_preset("small warehouse", n=4, seed=3)
    check("same seed -> identical run", a == b or {k: v for k, v in a.items() if k != "plan_ms"} == {k: v for k, v in b.items() if k != "plan_ms"})


# ----------------------------------------------------------------- twin mode
def test_twin():
    cfg = agv_config.DEFAULT
    sim = fleet.FleetSim(2, 4, set(), [((0, 0), E), ((0, 1), E)], mode="twin")
    out, _ = sim.backend.execute({0: ((0, 1), False)}, ["IDLE", "IDLE"])
    want = cfg.NODE_SPACING_CM - cfg.SONAR_AHEAD_CM - cfg.REAR_CM
    check("twin: an AGV standing on the next node reads as blocked on the sonar",
          out[0].hit and not out[0].moved and abs(out[0].cm - want) < 0.5, "%.1f cm (rear of the other body)" % out[0].cm)
    sim.backend.close()
    sim = fleet.FleetSim(2, 4, set(), [((0, 0), E), ((0, 2), E)], mode="twin")
    out, _ = sim.backend.execute({0: ((0, 1), True)}, ["IDLE", "IDLE"])
    check("twin: an AGV two nodes away does not block", not out[0].hit and out[0].moved and out[0].cm > 40, "%.1f cm" % out[0].cm)
    sim.backend.close()
    sim = fleet.FleetSim(2, 4, set(), [((0, 0), E), ((0, 1), E)], mode="twin")
    sim.cfg = cfg
    for lay in sim.backend.layers[:1]:
        lay.cfg = cfg.with_(SONAR_BLOCK_CM=5.0)                     # a blind sonar
    out, _ = sim.backend.execute({0: ((0, 1), True)}, ["IDLE", "IDLE"])
    check("twin: body-vs-body collision check catches a forced crash",
          out[0].fault == "COLLISION" and sim.backend.body_hits == 1)
    sim.backend.close()
    for name in ("head-on", "crossing", "swap", "corridor", "blocked goal"):
        g, _ = fleet_tasks.run_preset(name, planner="cbs")
        t, sim = fleet_tasks.run_preset(name, planner="cbs", mode="twin")
        ok = t["status"] == "OK" and at_goals(sim) and sim.backend.body_hits == 0 and t["collisions"] == 0 \
            and t["steps"] == g["steps"] and abs(t["time_s"] - g["time_s"]) <= 0.1 * g["time_s"] \
            and all(tw.at_node(a.node) for tw, a in zip(sim.backend.twins, sim.agents))
        check("twin %-12s same steps as grid mode, bodies never touch" % name, ok,
              "twin %.1f s, grid model %.1f s" % (t["time_s"], g["time_s"]))
    t, sim = fleet_tasks.run_preset("small warehouse", n=4, mode="twin", seed=1)
    check("twin warehouse, 4 AGVs, 12 jobs", t["status"] == "OK" and t["jobs_done"] == 12 and sim.backend.body_hits == 0,
          "%.0f s simulated, %d steps, robot seen on sonar %d times" % (t["time_s"], t["steps"], t["robot_blocks"]))
    r, sim = fleet_tasks.run_preset("corridor", planner="independent", mode="twin")
    check("twin, independent AGVs: the sonar sees the other body, deadlock is recovered",
          r["status"] == "OK" and r["robot_blocks"] >= 1 and r["interlocks"] == 0 and sim.backend.body_hits == 0,
          "sonar saw a robot %d times, deadlocks %d" % (r["robot_blocks"], r["deadlocks"]))


# ----------------------------------------------------------------- stress
def test_stress(count):
    t0 = time.time()
    status, coll, by = {}, 0, {}
    for seed in range(count):
        sc = fleet_tasks.random_scenario(seed)
        pl = fleet.PLANNERS[(seed // 3) % 3]
        bel = fleet.BELIEFS[(seed // 9) % 2]
        sim = sc.build(planner=pl, belief=bel, allocation=fleet_tasks.ALLOCATIONS[seed % 2], seed=seed, cbs_time=0.5)
        r = sim.run()
        bad = fleet.check_history(sim.history)
        coll += len(bad) + r["collisions"]
        status[r["status"]] = status.get(r["status"], 0) + 1
        by[pl] = by.get(pl, 0) + (r["status"] in ("OK", "PARTIAL"))
        if bad:
            print("   COLLISION in seed", seed, bad[:3])
    check("%d random fleet scenarios (2-6 AGVs, 3 planners, 2 belief modes, missions + jobs): ZERO collisions" % count,
          coll == 0, "%s  [%.0f s]" % (sorted(status.items()), time.time() - t0))
    check("every stress run terminated (no TIMEOUT)", "TIMEOUT" not in status and "RUNNING" not in status)
    t0 = time.time()
    n_twin = 12 if QUICK else 60
    hits, st = 0, {}
    for seed in range(n_twin):
        sc = fleet_tasks.random_scenario(seed, 5, 4)
        sim = sc.build(planner=fleet.PLANNERS[seed % 3], belief=fleet.BELIEFS[seed % 2], mode="twin", seed=seed, cbs_time=0.5)
        r = sim.run()
        hits += sim.backend.body_hits + len(fleet.check_history(sim.history))
        st[r["status"]] = st.get(r["status"], 0) + 1
    check("%d random scenarios on continuous twins (noise 0): bodies never touch, nobody gets lost" % n_twin,
          hits == 0 and not set(st) - {"OK", "PARTIAL", "DEADLOCK"}, "%s  [%.0f s]" % (sorted(st.items()), time.time() - t0))


def test_ui():
    try:
        import fleet_ui
    except ImportError as e:
        print("SKIP  fleet_ui not available (%s)" % e)
        return
    fleet_ui.selftest(check)


if __name__ == "__main__":
    t0 = time.time()
    test_reservations()
    test_checker()
    test_classics()
    test_cbs_optimal()
    test_beliefs()
    test_deadlock()
    test_tasks()
    test_twin()
    test_stress(200 if QUICK else 1000)
    test_ui()
    bad = [n for n, ok in results if not ok]
    print("\n%d / %d checks passed in %.0f s" % (len(results) - len(bad), len(results), time.time() - t0))
    if bad:
        print("FAILED:", *bad, sep="\n  ")
        sys.exit(1)
    print("ALL FLEET TESTS PASSED")
