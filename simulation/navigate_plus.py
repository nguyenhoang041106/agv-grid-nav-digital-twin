# navigate_plus.py -- grid_nav.navigate plus three abilities (desktop only):
#   1. any planner from planners.py
#   2. any belief model from sensing.py (repeat checks, expiry / decay)
#   3. patience: when no path is left it forgets what it believes and checks
#      again, instead of stopping -- needed when obstacles move or the sonar lies
#
# It still uses ONLY do(cmd) and blocked_ahead(), so it drives sim_core.World,
# worlds.TimedWorld and the twin's node layer without changes.

import grid_nav
import sensing


def navigate_plus(node, heading, goal, do, blocked_ahead, planner, belief=None, clock=None,
                  patience=0, on_plan=None, on_belief=None, max_cmds=None):
    """Returns (ARRIVED | NO_PATH, node, heading).

    clock()    seconds, for belief expiry (default: counts actions)
    patience   how many times it may forget everything and re-check when it sees
               no path; the count restarts every time the robot makes a hop
    max_cmds   safety stop for worlds that never settle
    """
    belief = belief or sensing.Belief()
    ticks = [0]
    if clock is None:
        clock = lambda: float(ticks[0])
    if max_cmds is None:
        max_cmds = 60 * planner.rows * planner.cols
    path = None
    stalls = 0
    cmds = 0

    def sync():
        """Make the planner's blocked set equal to the belief; True if it changed."""
        now = belief.blocked(clock())
        diff = now ^ planner.blocked
        for n in diff:
            planner.set_blocked(n, n in now)
        if diff and on_belief:
            on_belief(now)
        return bool(diff)

    while node != goal:
        if cmds > max_cmds:
            return grid_nav.NO_PATH, node, heading
        if sync():
            path = None
        if path is None or planner.replan_every_step:
            path = planner.plan(node, heading)
            if on_plan:
                on_plan(planner, path)
            if path is None:
                if stalls < patience and planner.blocked:
                    stalls += 1
                    belief.forget_all()             # look again before giving up
                    continue
                return grid_nav.NO_PATH, node, heading
        nxt = path[1]
        want = grid_nav.heading_of(node, nxt)
        t = grid_nav.turn_cmd(heading, want)
        if t:
            do(t)
            cmds += 1
            ticks[0] += 1
            heading = want
        belief.begin(nxt)
        while True:
            hit = blocked_ahead()
            cmds += 1
            ticks[0] += 1
            verdict = belief.update(nxt, hit, clock())
            if verdict != sensing.AGAIN:
                break
        if verdict == sensing.BLOCKED:
            sync()
            path = None
        else:
            do('F')
            cmds += 1
            ticks[0] += 1
            node = nxt
            path = path[1:]
            stalls = 0
    return grid_nav.ARRIVED, node, heading
