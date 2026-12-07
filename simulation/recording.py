# recording.py -- one mission stored as frames (every 10 ms) + events.
# Both simulators produce a Recording, so the UI has ONE playback path:
#   twin.run_mission()      continuous digital twin
#   grid_recording()        abstract grid mode (sim_core.World, interpolated)

import bisect
import math

import agv_config  # noqa: F401  (sets up the import path for grid_nav)
import grid_nav
import sim_core


def heading_angle(h):
    """grid heading (N,E,S,W) -> angle in radians, screen coords (y down, E = 0)."""
    return math.radians((h - 1) * 90.0)


class Frame:
    __slots__ = ("t", "x", "y", "th", "bits", "pl", "pr", "state", "sonar",
                 "node", "heading", "odo")

    def __init__(self, t, x, y, th, bits, pl, pr, state, sonar, node, heading, odo):
        self.t = t                # seconds
        self.x = x                # axle position, cm
        self.y = y
        self.th = th              # radians
        self.bits = bits          # tuple of bools (IR on tape) or None in grid mode
        self.pl = pl              # motor duty left / right (signed PWM)
        self.pr = pr
        self.state = state        # node-layer state name
        self.sonar = sonar        # None, or (distance_cm, blocked) while pinging
        self.node = node          # believed node
        self.heading = heading    # believed heading
        self.odo = odo            # distance driven so far, cm


class Recording:
    def __init__(self, mode, rows, cols, spacing, obstacles, start, heading, goal):
        self.mode = mode
        self.rows = rows
        self.cols = cols
        self.spacing = spacing
        self.obstacles = frozenset(obstacles)
        self.start = start
        self.start_heading = heading
        self.goal = goal
        self.frames = []
        self.events = []          # (frame_index, kind, data)
        self.outcome = "RUNNING"  # ARRIVED / NO_PATH / FALSE_NO_PATH / CRASH / LOST / WRONG_NODE
        self.success = False
        self.detail = ""
        self.commands = []
        self.dt = 0.01
        self._idx = None
        self._keys = {}
        self.n_sonar = 0
        self.final_obstacles = self.obstacles

    # -- event bookkeeping -------------------------------------------------
    def add_event(self, kind, data=None):
        self.events.append((max(0, len(self.frames) - 1), kind, data))

    def _index(self):
        if self._idx is None:
            self._idx = {}
            for i, kind, data in self.events:
                self._idx.setdefault(kind, []).append((i, data))
        return self._idx

    def upto(self, kind, frame_i):
        """All events of `kind` that happened at or before frame_i."""
        lst = self._index().get(kind, [])
        k = bisect.bisect_right([e[0] for e in lst], frame_i)
        return [e[1] for e in lst[:k]]

    def last(self, kind, frame_i, default=None):
        """Data of the newest event of `kind` at or before frame_i."""
        lst = self._index().get(kind)
        if not lst:
            return default
        if kind not in self._keys:
            self._keys[kind] = [e[0] for e in lst]
        k = bisect.bisect_right(self._keys[kind], frame_i)
        return lst[k - 1][1] if k else default

    def belief_at(self, frame_i):
        """Nodes the robot believes blocked (can shrink again with expiry)."""
        return set(self.last("belief", frame_i, ()))

    def obstacles_at(self, frame_i):
        """TRUE obstacles (they change in a dynamic world)."""
        return self.last("world", frame_i, self.obstacles)

    def plan_at(self, frame_i):
        return self.last("plan", frame_i)

    def stats_at(self, frame_i):
        cmds = self.upto("cmd", frame_i)
        return {
            "cmds": cmds,
            "moves": sum(1 for c in cmds if c == 'F'),
            "turns": sum(1 for c in cmds if c != 'F'),
            "sonar": len(self.upto("sonar", frame_i)),
            "learned": len(self.belief_at(frame_i)),
            "plans": len(self.upto("plan", frame_i)),
        }

    def state_runs(self):
        """[(first_frame, last_frame, state)] for the timeline bar."""
        runs = []
        for i, f in enumerate(self.frames):
            if runs and runs[-1][2] == f.state:
                runs[-1][1] = i
            else:
                runs.append([i, i, f.state])
        return runs

    @property
    def duration(self):
        return self.frames[-1].t if self.frames else 0.0


def judge(rec, status, physical_ok=True):
    """Compare the robot's own verdict with the ground truth (the world as it
    is at the END of the mission, which matters when obstacles move)."""
    truly = grid_nav.bfs(rec.start, rec.goal, rec.final_obstacles) is not None
    if status == grid_nav.ARRIVED:
        rec.outcome = "ARRIVED" if physical_ok else "WRONG_NODE"
        rec.success = physical_ok
    else:
        rec.outcome = "FALSE_NO_PATH" if truly else "NO_PATH"
        rec.success = not truly
    return rec


# ---------------------------------------------------------------------------
# grid mode: play sim_core.World and interpolate its events into frames
# ---------------------------------------------------------------------------
GRID_T = {'F': 0.55, 'L': 0.32, 'R': 0.32, 'U': 0.52, 'sonar': 0.28}


def _ease(u):
    return u * u * (3 - 2 * u)


def grid_recording(rows, cols, obstacles, start, heading, goal, spacing=30.0):
    """Plain sim_core.World driven by the unchanged grid_nav.navigate."""
    old = grid_nav.ROWS, grid_nav.COLS
    grid_nav.ROWS, grid_nav.COLS = rows, cols
    try:
        world = sim_core.World(obstacles, start, heading, goal)
        result = world.run()
        rec = from_world(world, None, None, rows, cols, spacing, obstacles)
        judge(rec, result.status)
        rec.events[-1] = (rec.events[-1][0], "done", rec.outcome)
    finally:
        grid_nav.ROWS, grid_nav.COLS = old
    return rec


def from_world(world, outcome, success, rows, cols, spacing, obstacles):
    """Turn the event log of a finished grid world into frames. If the world has
    a time model (worlds.TimedWorld) the animation uses those action times, so
    the clock in the UI is the predicted mission time."""
    rec = Recording("grid", rows, cols, spacing, obstacles, world.events[0][1],
                    world.events[0][2], world.goal)
    costs = getattr(world, "costs", None)
    dur = dict(GRID_T)
    if costs is not None:
        dur = {'F': costs.F, 'L': costs.T90, 'R': costs.T90, 'U': costs.T180, 'sonar': costs.SONAR}
    own_belief = not any(e[0] == 'belief' for e in world.events)
    node, h = rec.start, rec.start_heading
    th = heading_angle(h)
    st = {"t": 0.0, "odo": 0.0}
    learned = set()

    def emit(x, y, th, state, sonar=None):
        rec.frames.append(Frame(st["t"], x, y, th, None, 0, 0, state, sonar, node, h, st["odo"]))
        st["t"] += rec.dt

    def xy(n):
        return n[1] * spacing, n[0] * spacing

    emit(xy(node)[0], xy(node)[1], th, 'IDLE')
    for ev in world.events:
        kind = ev[0]
        x0, y0 = xy(node)
        if kind == 'sonar':
            ahead, hit = ev[1], ev[2]
            dist = spacing - 10.35 if hit else 999.0
            for _ in range(max(1, int(round(dur['sonar'] / rec.dt)))):
                emit(x0, y0, th, 'SONAR', (dist, hit))
            rec.add_event("sonar", (ahead, hit, dist))
            rec.n_sonar += 1
            if hit and own_belief:
                learned.add(ahead)
                rec.add_event("belief", frozenset(learned))
        elif kind == 'cmd':
            cmd, new_node, new_h = ev[1], ev[2], ev[3]
            n = max(1, int(round(dur[cmd] / rec.dt)))
            if cmd == 'F':
                x1, y1 = xy(new_node)
                for k in range(1, n + 1):
                    u = _ease(k / n)
                    st["odo"] += spacing / n
                    emit(x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, th, 'FOLLOW')
            else:
                d = {'L': -90.0, 'R': 90.0, 'U': -180.0}[cmd]
                for k in range(1, n + 1):
                    emit(x0, y0, th + math.radians(d) * _ease(k / n), 'TURN_BLIND')
                th += math.radians(d)
            node, h = new_node, new_h
            rec.frames[-1].node, rec.frames[-1].heading = node, h
            rec.add_event("cmd", cmd)
            rec.commands.append(cmd)
        elif kind in ('plan', 'belief', 'world', 'phase'):
            rec.add_event(kind, ev[1])
    for _ in range(25):
        emit(xy(node)[0], xy(node)[1], th, 'IDLE')
    rec.final_obstacles = frozenset(world.obstacles)
    rec.outcome, rec.success = outcome, success
    rec.add_event("done", outcome)
    return rec
