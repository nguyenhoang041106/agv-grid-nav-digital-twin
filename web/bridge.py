"""JSON front end of the simulator for the web demo.

Every function takes and returns a JSON string, so the browser only has to draw.
All behaviour comes from the existing modules; nothing is re-implemented here.
"""

import json
import os
import re

import compare
import fleet as fleet_mod
import fleet_tasks
import grid_nav
import telemetry
import twin
from agv_config import DEFAULT, noise_level

MISSION_STEP = 3      # keep every 3rd 10 ms frame
FLEET_STEP = 5        # keep every 5th 20 ms frame
MIN_SIDE, MAX_SIDE = 2, 5

_HERE = os.path.dirname(os.path.abspath(__file__))
_RUN_DIRS = (os.path.join(_HERE, "runs"),
             os.path.join(_HERE, "..", "simulation", "results", "real_runs"))

FLEET_SIZES = {"head-on": (2, 2, 2), "crossing": (4, 2, 4), "swap": (2, 2, 2),
               "corridor": (2, 2, 2), "blocked goal": (3, 3, 3), "small warehouse": (4, 2, 6)}


def _nodes(it):
    return sorted([list(n) for n in it])


def _safe(fn):
    def wrapped(arg="{}"):
        try:
            return json.dumps(fn(**json.loads(arg)))
        except Exception as e:                     # shown to the visitor, not swallowed
            return json.dumps({"error": "%s: %s" % (type(e).__name__, e)})
    return wrapped


# ---------------------------------------------------------------- one robot
def _sample(n, step):
    idx = list(range(0, n, step))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    return idx


def _paths(rec):
    """(frame, path) after every change of pose or belief, via grid_nav.bfs."""
    old = grid_nav.ROWS, grid_nav.COLS
    grid_nav.ROWS, grid_nav.COLS = rec.rows, rec.cols
    try:
        node, heading, belief = rec.start, rec.start_heading, set()

        def plan():
            return grid_nav.bfs(node, rec.goal, belief, heading) or []

        out = [(0, plan())]
        for i, kind, data in rec.events:
            if kind == "cmd":
                node, heading = grid_nav.apply_cmd(node, heading, data)
            elif kind == "belief":
                belief = set(data)
            else:
                continue
            out.append((i, plan()))
        return out
    finally:
        grid_nav.ROWS, grid_nav.COLS = old


def _robot():
    c = DEFAULT
    return {"front": c.FRONT_CM, "rear": c.REAR_CM, "width": c.BODY_W_CM, "track": c.TRACK_CM,
            "wheel_d": c.WHEEL_D_CM, "wheel_w": c.WHEEL_W_CM, "sensor_ahead": c.SENSOR_AHEAD_CM,
            "ir_count": c.IR_COUNT, "ir_pitch": c.IR_PITCH_CM, "sonar_ahead": c.SONAR_AHEAD_CM,
            "sonar_half_deg": c.SONAR_HALF_ANGLE_DEG, "tape": c.TAPE_W_CM,
            "overhang": c.TAPE_OVERHANG_CM, "box": c.OBSTACLE_CM}


def _mission(rec, paths=True):
    idx = _sample(len(rec.frames), MISSION_STEP)
    last = len(idx) - 1
    frames = []
    for i in idx:
        f = rec.frames[i]
        bits = -1 if f.bits is None else sum(1 << k for k, b in enumerate(f.bits) if b)
        cm = None if f.sonar is None else round(f.sonar[0], 1)
        frames.append([round(f.x, 2), round(f.y, 2), round(f.th, 3), bits, f.state,
                       cm, int(bool(f.sonar and f.sonar[1]))])

    events = []
    for i, kind, data in rec.events:
        if kind == "cmd":
            events.append([i, kind, data])
        elif kind == "sonar":
            events.append([i, kind, [list(data[0]), bool(data[1]),
                                     None if data[2] is None else round(data[2], 1)]])
        elif kind == "belief":
            events.append([i, kind, _nodes(data)])
        elif kind == "done":
            events.append([i, kind, data])
    if paths:
        events += [[i, "path", [list(n) for n in p]] for i, p in _paths(rec)]
    events.sort(key=lambda e: e[0])
    for e in events:
        e[0] = min(last, e[0] // MISSION_STEP)

    return {"rows": rec.rows, "cols": rec.cols, "spacing": rec.spacing, "robot": _robot(),
            "obstacles": _nodes(rec.obstacles), "start": list(rec.start), "goal": list(rec.goal),
            "outcome": rec.outcome, "success": rec.success, "duration": round(rec.sim_time, 2),
            "dt": rec.dt * MISSION_STEP, "frames": frames, "events": events}


@_safe
def drive(rows=3, cols=3, obstacles=(), noise=0, seed=0):
    if not (MIN_SIDE <= rows <= MAX_SIDE and MIN_SIDE <= cols <= MAX_SIDE):
        raise ValueError("grid must be %d to %d nodes per side" % (MIN_SIDE, MAX_SIDE))
    boxes = {(int(r), int(c)) for r, c in obstacles}
    rec = twin.run_mission(boxes, rows=rows, cols=cols,
                           noise=noise_level(noise) if noise else None, seed=seed)
    return _mission(rec)


# ------------------------------------------------------------- real vs twin
def _run_files():
    for d in _RUN_DIRS:
        if os.path.isdir(d):
            return {f[:-4].replace("_log", ""): os.path.join(d, f)
                    for f in sorted(os.listdir(d)) if f.endswith(".txt")}
    return {}


def _load(path):
    """(run, layout) of one log, or None if the log holds no mission."""
    runs = telemetry.load(path).runs
    if not runs:
        return None
    run = runs[-1]
    layout = {(int(a), int(b)) for a, b in re.findall(r"box_(\d)_(\d)", os.path.basename(path))}
    return run, (None if run.implicit else layout)


def _label(run_id, layout):
    head = run_id.split("_")[0]
    trial = re.search(r"_t(\d+)$", run_id)
    boxes = " and ".join("(%d,%d)" % n for n in sorted(layout or ()))
    text = "%s: %s" % (head, ("box at " + boxes) if boxes else "no boxes")
    return text + (", trial " + trial.group(1) if trial else "")


@_safe
def list_runs():
    out = []
    for run_id, path in _run_files().items():
        loaded = _load(path)
        if not loaded:
            continue
        real, tw, cmp = compare.compare_run(*loaded)
        out.append({"id": run_id, "label": _label(run_id, loaded[1]), "actions": len(cmp.rows),
                    "real_s": round(real.sim_time, 2), "twin_s": round(tw.sim_time, 2),
                    "same": cmp.diverged_at is None and cmp.real_status == cmp.twin_status,
                    "status": cmp.real_status})
    return out


@_safe
def compare_run(id):
    path = _run_files().get(id)           # only known ids, never a caller's path
    loaded = path and _load(path)
    if not loaded:
        raise ValueError("unknown run")
    real, tw, cmp = compare.compare_run(*loaded)
    return {"real": _mission(real, paths=False), "twin": _mission(tw, paths=False),
            "rows": [list(r) for r in compare.table_rows(cmp)], "verdict": cmp.verdict()}


# -------------------------------------------------------------------- fleet
@_safe
def fleet_presets():
    return [{"name": name, "n": FLEET_SIZES[name][0], "min_n": FLEET_SIZES[name][1],
             "max_n": FLEET_SIZES[name][2]} for name, _ in fleet_tasks.PRESETS]


@_safe
def fleet(name, n=None, planner="prioritized", seed=0):
    if name not in fleet_tasks.PRESET:
        raise ValueError("unknown scenario")
    if planner not in fleet_mod.PLANNERS:
        raise ValueError("unknown planner")
    default, lo, hi = FLEET_SIZES[name]
    n = max(lo, min(hi, n or default))
    sc = fleet_tasks.PRESET[name](n, seed)
    sim = sc.build(planner=planner, seed=seed, record=True)
    result = sim.run()
    rec = sim.rec

    idx = _sample(rec.nframes, FLEET_STEP)
    last = len(idx) - 1
    frames = [[[round(rec.frames[a][i].x, 1), round(rec.frames[a][i].y, 1),
                round(rec.frames[a][i].th, 2), rec.frames[a][i].state] for i in idx]
              for a in range(rec.n)]
    ticks = []
    for i, kind, data in rec.events:
        if kind != "tick":
            continue
        jobs = data.get("jobs")
        ticks.append([min(last, i // FLEET_STEP), {
            "time": round(data["time"], 1),
            "paths": [[list(p) for p in path] for path in data["paths"]],
            "labels": [a[0] for a in data["agents"]],
            "jobs_done": None if jobs is None else sum(1 for j in jobs if j[1] == "DONE"),
            "jobs": None if jobs is None else len(jobs)}])

    keep = ("status", "detail", "steps", "time_s", "collisions", "deadlocks", "conflicts",
            "replans", "discovered", "waits", "jobs", "jobs_done", "throughput")
    return {"rows": sc.rows, "cols": sc.cols, "spacing": rec.spacing, "note": sc.note,
            "known": _nodes(sc.known), "hidden": _nodes(sc.hidden),
            "pickups": _nodes(sc.pickups), "drops": _nodes(sc.drops),
            "goals": [None if g is None else list(g) for g in (sc.goals or [None] * sim.n)],
            "dt": rec.dt * FLEET_STEP, "frames": frames, "ticks": ticks,
            "result": {k: result[k] for k in keep if k in result}}
