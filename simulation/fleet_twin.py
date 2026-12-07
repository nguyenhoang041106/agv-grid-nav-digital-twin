# fleet_twin.py -- the fleet executor (fleet.FleetSim) on continuous digital twins.
#
# Every AGV is a twin.Twin + node_layer.NodeLayer, exactly the single-robot stack
# of the single-robot simulator (nothing in twin.py / node_layer.py is changed, they are subclassed):
#   RobotArena  the arena as ONE robot sees it: the static boxes plus the bodies
#               (16 x 13 cm) of all other AGVs. The HC-SR04 beam rays hit those
#               bodies, so an AGV standing on the next node reads as blocked.
#   FleetTwin   Twin + body-vs-body collision check on every 10 ms tick.
#   TwinBackend runs all robots in lock step: NodeLayer.do() is blocking code,
#               so every robot gets its own thread and the threads take turns,
#               one 10 ms physics tick each (deterministic, no real time).
#
# A fleet step ends when the slowest robot has finished its action; the others
# stand still and keep ticking. All of this is simulation.

import math
import threading

import agv_config  # noqa: F401   (import path for grid_nav)
import grid_nav
import twin as twin_mod
from node_layer import NodeLayer, NodeFault
from fleet import FleetRec, StepResult, IDLE_STEP_S


def ray_poly(ox, oy, dx, dy, corners):
    """Distance along a ray to a convex polygon (inf if it misses)."""
    best = math.inf
    n = len(corners)
    for k in range(n):
        ax, ay = corners[k]
        bx, by = corners[(k + 1) % n]
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((ax - ox) * ey - (ay - oy) * ex) / den
        u = ((ax - ox) * dy - (ay - oy) * dx) / den
        if t >= 0.0 and 0.0 <= u <= 1.0 and t < best:
            best = t
    return best


def polys_hit(a, b):
    """Separating-axis test for two convex polygons (lists of corners)."""
    for poly in (a, b):
        n = len(poly)
        for k in range(n):
            nx = poly[(k + 1) % n][1] - poly[k][1]
            ny = poly[k][0] - poly[(k + 1) % n][0]
            pa = [p[0] * nx + p[1] * ny for p in a]
            pb = [p[0] * nx + p[1] * ny for p in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


class RobotArena(twin_mod.Arena):
    """The arena seen by robot `me`: boxes + the bodies of the other robots."""

    def __init__(self, cfg, rows, cols, obstacles, backend, me):
        twin_mod.Arena.__init__(self, cfg, rows, cols, obstacles)
        self.backend, self.me = backend, me

    def ray_hit(self, ox, oy, dx, dy):
        best = twin_mod.Arena.ray_hit(self, ox, oy, dx, dy)
        for k, other in enumerate(self.backend.twins):
            if k != self.me:
                d = ray_poly(ox, oy, dx, dy, other.body_corners())
                if d < best:
                    best = d
        return best


class _Frames:
    def __init__(self, frames):
        self.frames = frames


class _Quit(BaseException):
    pass


class FleetTwin(twin_mod.Twin):
    def __init__(self, cfg, arena, node, heading, noise, seed, rec, backend, idx):
        self.backend, self.idx = backend, idx
        twin_mod.Twin.__init__(self, cfg, arena, node, heading, noise, seed, rec)

    def wait_ms(self, ms):
        for _ in range(max(1, int(round(ms / self.cfg.LOOP_MS)))):
            self._tick()
            self.backend.yield_tick(self.idx)

    def _tick(self):
        twin_mod.Twin._tick(self)
        self.backend.check_bodies(self)


class _Worker(threading.Thread):
    """One robot's blocking NodeLayer code, advanced one tick at a time."""

    def __init__(self, backend, idx):
        threading.Thread.__init__(self, daemon=True)
        self.backend, self.idx = backend, idx
        self.twin, self.layer = backend.twins[idx], backend.layers[idx]
        self.go = threading.Semaphore(0)
        self.done = threading.Semaphore(0)
        self.cmd = None
        self.busy = self.quit = False
        self.result = None

    def _act(self, nxt, allow):
        lay = self.layer
        want = grid_nav.heading_of(lay.node, nxt)
        t = grid_nav.turn_cmd(lay.heading, want)
        if t:
            lay.do(t)
        hit = lay.blocked_ahead()                       # the real sonar model
        moved = False
        if not hit and allow:
            lay.do('F')
            moved = True
            if not self.twin.at_node(nxt):
                return StepResult(hit, False, lay.heading, "WRONG_NODE", lay.last_sonar_cm)
        return StepResult(hit, moved, lay.heading, None, lay.last_sonar_cm)

    def run(self):
        self.go.acquire()
        while not self.quit:
            nxt, allow = self.cmd
            try:
                self.result = self._act(nxt, allow)
            except twin_mod.TwinCrash:
                self.result = StepResult(False, False, self.layer.heading, "COLLISION")
                self.backend.crashed = True
            except NodeFault as e:
                self.result = StepResult(False, False, self.layer.heading, "LOST")
                self.backend.detail = e.kind
            except _Quit:
                break
            self.twin.stop()
            self.twin.state = 'IDLE' if not self.result.fault else self.result.fault
            try:
                twin_mod.Twin._tick(self.twin)          # this robot's tick of the round
            except twin_mod.TwinCrash:
                pass
            self.busy = False
            self.done.release()
            self.go.acquire()
        self.done.release()


class TwinBackend:
    mode = "twin"

    def __init__(self, sim, noise=None, seed=0, record=False):
        cfg = sim.cfg
        self.sim, self.cfg = sim, cfg
        self.crashed = False
        self.detail = ""
        self.body_hits = 0
        self.rec = FleetRec("twin", sim.rows, sim.cols, cfg.NODE_SPACING_CM, sim.n,
                            sim.obstacles, sim.known, cfg.LOOP_MS / 1000.0) if record else None
        self.twins, self.layers = [], []
        for a in sim.agents:
            arena = RobotArena(cfg, sim.rows, sim.cols, sim.obstacles, self, a.i)
            stub = _Frames(self.rec.frames[a.i]) if record else None
            t = FleetTwin(cfg, arena, a.node, a.heading, noise, seed * 101 + a.i, stub, self, a.i)
            self.twins.append(t)
        for a, t in zip(sim.agents, self.twins):
            lay = NodeLayer(t, cfg, a.node, a.heading, lambda s, t=t: setattr(t, "state", s))
            t.layer = lay
            self.layers.append(lay)
            if record:
                self.rec.frames[a.i][0].node, self.rec.frames[a.i][0].heading = a.node, a.heading
        self.workers = [_Worker(self, i) for i in range(sim.n)]
        for w in self.workers:
            w.start()

    # called from the robot threads -------------------------------------
    def yield_tick(self, idx):
        w = self.workers[idx]
        w.done.release()
        w.go.acquire()
        if w.quit:
            raise _Quit()

    def check_bodies(self, t):
        if self.crashed:
            return
        mine = None
        for o in self.twins:
            if o is t or abs(o.x - t.x) > 24.0 or abs(o.y - t.y) > 24.0:
                continue
            if mine is None:
                mine = t.body_corners()
            if polys_hit(mine, o.body_corners()):
                self.body_hits += 1
                self.crashed = True
                t.stop()
                raise twin_mod.TwinCrash()

    # called by FleetSim -------------------------------------------------
    def execute(self, acts, labels):
        for i, t in enumerate(self.twins):
            if i not in acts:
                t.state = labels[i]
        for i, act in acts.items():
            w = self.workers[i]
            w.cmd, w.busy, w.result = act, True, None
        ticks = 0
        least = 0 if acts else int(IDLE_STEP_S * 1000 / self.cfg.LOOP_MS)
        while ticks < least or any(self.workers[i].busy for i in acts):
            for w in self.workers:
                if w.busy:
                    w.go.release()
                    w.done.acquire()
                else:
                    try:
                        w.twin._tick()
                    except twin_mod.TwinCrash:
                        pass
            ticks += 1
        out = {i: self.workers[i].result for i in acts}
        return out, ticks * self.cfg.LOOP_MS / 1000.0

    def close(self):
        for w in self.workers:
            w.quit = True
            w.go.release()
        for w in self.workers:
            w.join(timeout=2.0)
        if self.rec is not None:                        # a short tail so playback ends calmly
            for t in self.twins:
                t.state = 'IDLE'
            for _ in range(25):
                for t in self.twins:
                    try:
                        twin_mod.Twin._tick(t)
                    except twin_mod.TwinCrash:
                        pass


if __name__ == "__main__":
    import fleet
    res, sim = fleet.run_missions(3, 5, {(0, 2)}, [((1, 0), grid_nav.E), ((1, 4), grid_nav.W)],
                                  [(1, 4), (1, 0)], planner="cbs", mode="twin")
    print("head-on on twins:", res["status"], "steps", res["steps"], "%.1f s" % res["time_s"],
          "body hits", sim.backend.body_hits)
