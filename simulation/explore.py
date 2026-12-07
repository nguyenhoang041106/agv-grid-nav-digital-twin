# explore.py -- exploration mode: map first, then drive the optimal route.
#
# Phase 1 EXPLORE  sense every node that can be reached. A node is "known" once
#                  the robot stood on it or pinged it from a neighbour. At each
#                  stop it pings all unknown neighbours, then drives (through
#                  known-free nodes, no sonar needed) to the closest node that
#                  still has unknown neighbours.
# Phase 2 RETURN   drive back to the start.
# Phase 3 RUN      time-optimal route start -> goal on the finished map. With
#                  trust_map=True it skips the sonar checks (static world only).
#
# Uses only do(cmd) and blocked_ahead(), like grid_nav.navigate.

import grid_nav
import planners


def explore_then_run(node, heading, goal, do, blocked_ahead, rows, cols, costs=None,
                     trust_map=True, clock=None, on_plan=None, on_belief=None, on_phase=None):
    """Returns (status, node, heading, info). info has the known map and the
    time spent in each phase (if a clock is given)."""
    costs = costs or planners.measure_costs()
    clock = clock or (lambda: 0.0)
    start = node
    free = {node}
    blocked = set()
    nav = planners.TimePlanner(rows, cols, goal, costs, sonar=False)
    for r in range(rows):                               # unknown = not drivable yet
        for c in range(cols):
            if (r, c) != node:
                nav.set_blocked((r, c), True)
    info = {"expansions": 0, "plans": 0}
    t0 = clock()

    def phase(name):
        if on_phase:
            on_phase(name)

    def unknown(n):
        out = []
        for h in range(4):
            v = grid_nav.step(n, h)
            if 0 <= v[0] < rows and 0 <= v[1] < cols and v not in free and v not in blocked:
                out.append((v, h))
        return out

    def turn_to(h):
        nonlocal heading
        t = grid_nav.turn_cmd(heading, h)
        if t:
            do(t)
            heading = h

    def drive(path):
        nonlocal node
        for nxt in path[1:]:
            turn_to(grid_nav.heading_of(node, nxt))
            do('F')
            node = nxt

    def goto(targets):
        nav.targets = set(targets)
        path = nav.plan(node, heading)
        if on_plan:
            on_plan(nav, path)
        if path:
            drive(path)
        return path is not None

    phase("EXPLORE")
    while True:
        todo = unknown(node)
        while todo:                                     # cheapest turn first
            todo.sort(key=lambda e: costs.turn(heading, e[1]))
            v, h = todo.pop(0)
            turn_to(h)
            if blocked_ahead():
                blocked.add(v)
                if on_belief:
                    on_belief(blocked)
            else:
                free.add(v)
                nav.set_blocked(v, False)
        open_nodes = [n for n in free if unknown(n)]
        if not open_nodes or not goto(open_nodes):
            break
    info["free"], info["blocked"] = set(free), set(blocked)

    phase("RETURN")
    goto([start])
    info["t_explore"] = clock() - t0

    phase("RUN")
    t1 = clock()
    if goal not in free:
        status = grid_nav.NO_PATH                       # every reachable node is known
    elif trust_map:
        goto([goal])
        status = grid_nav.ARRIVED
    else:
        run = planners.TimePlanner(rows, cols, goal, costs)
        status, node, heading = planners.navigate(run, node, heading, goal, do, blocked_ahead,
                                                  set(blocked), on_plan)
        info["expansions"] += run.n_expanded
        info["plans"] += run.n_plans
    info["t_run"] = clock() - t1
    info["expansions"] += nav.n_expanded
    info["plans"] += nav.n_plans
    info["runtime"] = nav.runtime
    return status, node, heading, info
