# fit_calibration.py -- fit the twin's parameters to one lab session.
#
#   python simulation/calibration/fit_calibration.py DATA_FOLDER
#
# DATA_FOLDER holds cal_log.csv (from the robot) and measurements.json (typed by
# you). Writes calibration.json and calibration_report.md into the same folder.
# Only records of the 'fit' set produce values; the 'check' set is only used to
# compare the default twin with the calibrated one.

import argparse
import json
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.dirname(HERE))
sys.path.insert(0, HERE)

import calibrated
from agv_config import DEFAULT, REALISTIC
import compare
import grid_nav
import twin as twin_mod

EDGES_PER_RUN_MIN = 4
BAD_RUN_CM = 0.3              # a stripe run that misses the fit by more than this is dropped
MAX_EVENTS = 700              # same as board/cal.py
NOISE_KEYS = ("sonar_sigma_cm", "sonar_miss", "sonar_false_pos", "ir_flip",
              "wheel_imbalance", "turn_error")


# ---------------------------------------------------------------------------
# reading
# ---------------------------------------------------------------------------
def _events(text):
    out = []
    for item in text.split(";"):
        t, bits = item.split(":")
        out.append((int(t), bits))
    return out


def parse_log(text):
    """cal_log.csv -> list of records. 'discard,ID' drops the latest run ID; a
    run that appears again replaces the earlier one."""
    records = []
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        p = line.split(",")
        try:
            kind = p[0]
            if kind == "ir":
                r = dict(set=p[1], pos=float(p[2]), n=int(p[3]), counts=[int(c) for c in p[4:9]])
                if len(r["counts"]) != 5:
                    raise ValueError
            elif kind == "cone":
                r = dict(set=p[1], dist=float(p[2]), lat=float(p[3]),
                         pings=[float(x) for x in p[5].split(";")])
            elif kind == "noise":
                r = dict(set=p[1], what=p[2], true=float(p[3]),
                         pings=[float(x) for x in p[5].split(";")])
            elif kind == "run":
                r = dict(id=p[1], test=p[2], set=p[3], left=int(p[4]), right=int(p[5]),
                         max_ms=int(p[6]), n=int(p[7]), us=int(p[8]), events=_events(p[9]))
            elif kind == "sq":
                r = dict(id=p[1], set=p[2], status=p[3],
                         times=[(c.split(":")[0], int(c.split(":")[1])) for c in p[4].split(";") if c])
            elif kind == "cfg":
                r = dict(values={k: float(v) for k, v in (x.split("=") for x in p[1:])})
            elif kind == "discard":
                for i in range(len(records) - 1, -1, -1):
                    if records[i].get("id") == p[1]:
                        del records[i]
                        break
                continue
            else:
                raise ValueError
        except (ValueError, IndexError):
            raise ValueError("cal_log.csv line %d is damaged: %s" % (number, line[:60]))
        r["kind"] = kind
        if "id" in r:                   # armed again: the same number runs again
            records = [x for x in records if x.get("id") != r["id"]]
        records.append(r)
    return records


def load(folder):
    with open(os.path.join(folder, "cal_log.csv"), encoding="utf-8") as f:
        text = f.read()
    meas = {}
    path = os.path.join(folder, "measurements.json")
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            meas = json.load(f)
    synthetic = "# SYNTHETIC" in text or bool(meas.get("synthetic"))
    records = parse_log(text)
    bad = set(meas.get("discard", []))
    records = [r for r in records if r.get("id") not in bad]
    return SimpleNamespace(records=records, meas=meas, synthetic=synthetic)


def _pick(data, kind, set_, test=None):
    return [r for r in data.records if r["kind"] == kind and r["set"] == set_
            and (test is None or r.get("test") == test)]


def _tape_width(meas):
    w = meas.get("tape_width_cm")
    if not w:
        return 4.5
    return float(np.mean(w))


# ---------------------------------------------------------------------------
# IR bar: how wide the sensors see the tape, and their pitch
# ---------------------------------------------------------------------------
def _ir_arrays(recs):
    pos = np.array([r["pos"] for r in recs])
    on = np.array([[c * 2 > r["n"] for c in r["counts"]] for r in recs])
    return pos, on


def _ir_wrong(pos, on, width, pitch, centres, signs=(1.0,)):
    """Fewest wrong readings over the unknown ruler offset -> (count, offsets)."""
    best, where = None, []
    idx = (np.arange(5) - 2) * pitch
    for sign in signs:
        x = sign * pos[:, None] + idx[None, :]
        pred = np.abs(x[None, :, :] - centres[:, None, None]) <= width / 2.0
        wrong = (pred != on[None, :, :]).sum(axis=(1, 2))
        low = int(wrong.min())
        if best is None or low < best:
            best, where = low, [(sign, c) for c in centres[wrong == low]]
        elif low == best:
            where += [(sign, c) for c in centres[wrong == low]]
    return best, where


def _centres(pos, sign_free=False):
    lim = float(np.abs(pos).max()) + 8.0
    return np.arange(-lim, lim, 0.02)


def fit_ir(recs):
    pos, on = _ir_arrays(recs)
    if len(recs) < 12 or not on.any():
        return None
    centres = _centres(pos)
    signs = (1.0, -1.0)
    best, sols = None, []
    for width in np.arange(3.0, 5.801, 0.05):
        for pitch in np.arange(2.00, 2.4401, 0.02):
            wrong, where = _ir_wrong(pos, on, width, pitch, centres, signs)
            if best is None or wrong < best:
                best, sols = wrong, []
            if wrong == best:
                sols.append((width, pitch, len(where), where[0][0]))
    weight = np.array([s[2] for s in sols], float)
    widths = np.array([s[0] for s in sols])
    pitches = np.array([s[1] for s in sols])
    sign = sols[int(weight.argmax())][3]
    return dict(width=float(np.average(widths, weights=weight)),
                pitch=float(np.average(pitches, weights=weight)),
                width_range=[float(widths.min()), float(widths.max())],
                wrong=best, readings=int(on.size), mirrored=bool(sign < 0))


# ---------------------------------------------------------------------------
# sonar
# ---------------------------------------------------------------------------
def _cone_points(recs):
    """(distance, side offset, fraction of pings that saw the box)."""
    out = []
    for r in recs:
        d = r["dist"]
        frac = np.mean([d - 4.0 <= x <= d + 15.0 for x in r["pings"]])
        out.append((d, r["lat"], float(frac)))
    return out


def _sees(cfg, dist, lat, box):
    """Does the twin's ray fan hit a box whose front face is dist ahead of the sonar?"""
    arena = twin_mod.Arena(cfg, 1, 1)
    arena.boxes = [(dist, lat - box / 2.0, dist + box, lat + box / 2.0)]
    half = math.radians(cfg.SONAR_HALF_ANGLE_DEG)
    for i in range(cfg.SONAR_RAYS):
        a = -half + 2 * half * i / (cfg.SONAR_RAYS - 1)
        if arena.ray_hit(0.0, 0.0, math.cos(a), math.sin(a)) < math.inf:
            return True
    return False


def _cone_wrong(points, half, shift, box):
    cfg = DEFAULT.with_(SONAR_HALF_ANGLE_DEG=half)
    return sum(_sees(cfg, d, lat - shift, box) != (frac >= 0.5) for d, lat, frac in points)


def fit_cone(recs, box):
    points = _cone_points(recs)
    seen = [f >= 0.5 for _, _, f in points]
    if len(points) < 8 or all(seen) or not any(seen):
        return None
    best, sols = None, []
    for half in np.arange(5.0, 40.01, 0.5):
        for shift in np.arange(-4.0, 4.01, 0.25):
            wrong = _cone_wrong(points, float(half), float(shift), box)
            if best is None or wrong < best:
                best, sols = wrong, []
            if wrong == best:
                sols.append((float(half), float(shift)))
    halves = [s[0] for s in sols]
    return dict(half_deg=float(np.median(halves)), shift_cm=float(np.median([s[1] for s in sols])),
                range_deg=[min(halves), max(halves)], wrong=best, positions=len(points))


def sonar_stats(recs):
    """Per-ping statistics of noise records -> dict (missing keys = not measured)."""
    out = {}
    hits, misses, total, bias = [], 0, 0, []
    for r in recs:
        if r["what"] == "box":
            good = np.array([x for x in r["pings"] if abs(x - r["true"]) <= 4.0])
            total += len(r["pings"])
            misses += sum(x > r["true"] + 4.0 for x in r["pings"])
            if len(good) > 5:
                bias.append(float(np.median(good) - r["true"]))
                hits.extend(good - np.median(good))
    if total:
        out["sonar_miss"] = misses / total
        out["box_pings"] = total
    if hits:
        h = np.array(hits)
        mad = 1.4826 * float(np.median(np.abs(h - np.median(h))))
        core = h[np.abs(h) <= max(1.0, 4 * mad)]
        out["sonar_sigma_cm"] = float(np.std(core))
        out["bias_cm"] = float(np.mean(bias))
    empty = [x for r in recs if r["what"] == "empty" for x in r["pings"]]
    short_box = [x for r in recs if r["what"] == "box" for x in r["pings"] if x < r["true"] - 4.0]
    if empty:
        short = sum(x <= 30.0 for x in empty) + len(short_box)
        n = len(empty) + sum(len(r["pings"]) for r in recs if r["what"] == "box")
        out["sonar_false_pos"] = short / n
        out["false_pings"] = n
    return out


# ---------------------------------------------------------------------------
# motors: speed per PWM and one lag, from stripe edges
# ---------------------------------------------------------------------------
def stripe_times(run, min_ms=8.0):
    """Times (s) at which the MIDDLE sensor changed and stayed changed."""
    ev = [(t, b[2] == "1") for t, b in run["events"]]
    # the starting level is the first one that holds, not whatever the first sample said
    start = next(i for i, (t, on) in enumerate(ev)
                 if not any(on2 != on and t2 - t < min_ms * 1000 for t2, on2 in ev[i + 1:]))
    level = ev[start][1]
    out = []
    for i, (t, on) in enumerate(ev[start + 1:], start + 1):
        if on == level:
            continue
        back = next((t2 for t2, on2 in ev[i + 1:] if on2 == level), None)
        if back is not None and back - t < min_ms * 1000:
            continue                                  # a flicker
        level = on
        out.append((t / 1e6, on))
    return out


def _edge_positions(times, edges):
    """Nominal stripe edge for each change: near edge when it turns on, far when off."""
    pos, sign = [], []
    k = 0
    for i, (_, on) in enumerate(times):
        stripe = i // 2
        if stripe >= len(edges) or on != (i % 2 == 0):
            break
        pos.append(edges[stripe][0 if on else 1])
        sign.append(1.0 if on else -1.0)              # + inset when on, - when off
        k += 1
    return np.array(pos), np.array(sign), np.array([t for t, _ in times[:k]])


def _travel(t, tau):
    return t - tau * (1.0 - np.exp(-t / tau))


def fit_ladder(runs, meas, inset_prior, warnings):
    edges = meas.get("ladder_edges_cm")
    if not edges:
        return None
    usable, stalled = [], []
    for r in runs:
        times = stripe_times(r)
        pos, sign, t = _edge_positions(times, edges)
        if len(t) >= EDGES_PER_RUN_MIN:
            usable.append((r["left"], pos, sign, t, r["id"]))
        elif not times:
            stalled.append(r["left"])
            warnings.append("%s (PWM %d): the sensor saw no stripe; counted as not moving" % (r["id"], r["left"]))
        else:
            warnings.append("%s (PWM %d): fewer than %d stripe edges, not used" % (r["id"], r["left"], EDGES_PER_RUN_MIN))
    if not usable:
        return None
    sd0 = float(meas.get("start_mark_accuracy_cm", 0.2))

    def solve(sample):
        pwms = sorted({u[0] for u in sample})

        def res(p):
            tau, d0, inset = p[0], p[1], p[2]
            out = []
            for pwm, pos, sign, t, _ in sample:
                v = p[3 + pwms.index(pwm)]
                out.append((pos + sign * inset - d0 - v * _travel(t, tau)) / 0.08)
            out.append(np.array([d0 / sd0, (inset - inset_prior) / 0.1]))
            return np.concatenate(out)
        v0 = []
        for pwm in pwms:
            own = [u for u in sample if u[0] == pwm]
            v0.append(np.mean([(u[1][-1] - u[1][0]) / (u[3][-1] - u[3][0]) for u in own]) if own else 20.0)
        start = [0.06, 0.0, inset_prior] + v0
        lo = [0.003, -1.0, -0.3] + [0.5] * len(pwms)
        hi = [0.5, 1.0, 0.8] + [80.0] * len(pwms)
        return least_squares(res, start, bounds=(lo, hi), loss="soft_l1").x

    def misfit(x, pwms, u):
        pwm, pos, sign, t, _ = u
        return pos + sign * x[2] - x[1] - x[3 + pwms.index(pwm)] * _travel(t, x[0])

    while True:                       # drop the worst run until all of them fit
        x = solve(usable)
        pwms = sorted({u[0] for u in usable})
        errs = [math.sqrt(np.mean(np.square(misfit(x, pwms, u)))) for u in usable]
        worst = int(np.argmax(errs))
        if errs[worst] <= BAD_RUN_CM or len(usable) <= 3:
            break
        warnings.append("%s (PWM %d): stripe times do not fit the other runs (%.1f cm), not used"
                        % (usable[worst][4], usable[worst][0], errs[worst]))
        del usable[worst]
    rng = np.random.default_rng(0)
    groups = {p: [u for u in usable if u[0] == p] for p in pwms}
    taus = []
    for _ in range(100):
        sample = []
        for g in groups.values():
            sample += [g[i] for i in rng.integers(0, len(g), len(g))]
        taus.append(solve(sample)[0])
    speeds = {int(p): float(x[3 + i]) for i, p in enumerate(pwms)}
    for p in set(stalled):
        speeds.setdefault(int(p), 0.0)
    rms = np.concatenate([misfit(x, pwms, u) for u in usable])
    return dict(tau=float(x[0]), d0=float(x[1]), inset=float(x[2]), speeds=speeds,
                tau_range=[float(np.percentile(taus, 5)), float(np.percentile(taus, 95))],
                stalled=sorted(set(stalled)), runs=len(usable),
                rms_cm=float(np.sqrt(np.mean(np.square(rms)))))


# ---------------------------------------------------------------------------
# spin and drift
# ---------------------------------------------------------------------------
def arm_times(run):
    return [t for t, on in stripe_times(run) if on]


def spin_rate(run):
    """deg/s over whole turns after the first arm, or None."""
    a = arm_times(run)
    turns = (len(a) - 1) // 4
    if turns < 1:
        return None
    return 360.0 * turns / (a[4 * turns] - a[0])


def fit_spin(runs, cfg):
    tracks, groups = [], {}
    for r in runs:
        w = spin_rate(r)
        if w is None:
            continue
        v = cfg.wheel_speed(abs(r["left"]))           # per wheel, before the R_SCALE
        tracks.append(2.0 * v / math.radians(w))
        groups.setdefault(r["left"], []).append(w)    # same PWM and direction
    if not tracks:
        return None
    dev, dof = 0.0, 0                                 # the twin redraws the rate once per spin
    for g in groups.values():
        if len(g) > 1:
            m = np.mean(g)
            dev += sum(((x - m) / m) ** 2 for x in g)
            dof += len(g) - 1
    return dict(track=float(np.mean(tracks)), sd=float(np.std(tracks)), runs=len(tracks),
                turn_error=float(math.sqrt(dev / dof)) if dof else None, turn_dof=dof)


def fit_drift(runs, meas, cfg):
    values, twin_own = [], {}
    track = cfg.TRACK_CM
    for r in runs:
        m = meas.get("timed", {}).get(r["id"])
        if m and m.get("right_cm") is not None and m.get("distance_cm"):
            d = float(m["distance_cm"])
            key = (r["left"], r["max_ms"])
            if key not in twin_own:               # duty rounding alone already bends the path
                _, x, y, _ = _sim_drive(cfg, r["left"], r["right"], r["max_ms"])
                twin_own[key] = -2.0 * y[-1] * track / (x[-1] ** 2 + y[-1] ** 2)
            values.append(-2.0 * float(m["right_cm"]) * track / (d * d) - twin_own[key])
    if len(values) < 3:
        return None
    return dict(bias=float(np.mean(values)), sd=float(np.std(values, ddof=1)),
                rms=float(math.sqrt(np.mean(np.square(values)))), runs=len(values))


def ir_flip_rate(runs, short_ms=5.0):
    """Fraction of time a sensor showed the opposite level for less than
    short_ms. Stripe and plain-floor runs only: on a spin the sensors clip the
    corners of the crossing, which looks like a flicker but is real tape."""
    short, total = 0.0, 0.0
    for r in runs:
        if r["test"] not in ("ladder", "timed"):
            continue
        ev = r["events"]
        total += 5 * r["us"]
        for s in range(5):
            changes = [t for (t, b), (_, prev) in zip(ev[1:], ev) if b[s] != prev[s]]
            i = 0
            while i + 1 < len(changes):
                if changes[i + 1] - changes[i] < short_ms * 1000:
                    short += changes[i + 1] - changes[i]
                    i += 2                      # left and came back
                else:
                    i += 1
    return short / total if total else None


# ---------------------------------------------------------------------------
# check runs: default twin against calibrated twin
# ---------------------------------------------------------------------------
def _open_floor(cfg, noise=None):
    return twin_mod.Twin(cfg, twin_mod.Arena(cfg, 1, 1), (0, 0), grid_nav.E, noise)


def _sim_drive(cfg, left, right, ms, coast_ms=1000):
    """(times s, x, y, heading) of the twin driven for ms, then stopped."""
    t = _open_floor(cfg)
    out = [(0.0, t.x, t.y, t.th)]
    t.drive(left, right)
    for i in range(int(round((ms + coast_ms) / cfg.LOOP_MS))):
        if i == int(round(ms / cfg.LOOP_MS)):
            t.stop()
        t.wait_ms(cfg.LOOP_MS)
        out.append((t.t_ms / 1000.0, t.x, t.y, t.th))
    return np.array(out).T


def _check(name, unit, default, cal, n, note=""):
    return dict(name=name, unit=unit, default=float(default), calibrated=float(cal), n=int(n), note=note)


def run_checks(data, default_cfg, cal_cfg, res):
    out = []
    meas = data.meas
    box = float(meas.get("box_width_cm") or 8.0)

    recs = _pick(data, "ir", "check")
    if recs and res.get("ir"):
        pos, on = _ir_arrays(recs)
        sign = -1.0 if res["ir"]["mirrored"] else 1.0
        wrong = [_ir_wrong(pos, on, c.TAPE_W_CM, c.IR_PITCH_CM, _centres(pos), (sign,))[0]
                 for c in (default_cfg, cal_cfg)]
        out.append(_check("IR sensor readings wrong", "%", 100.0 * wrong[0] / on.size,
                          100.0 * wrong[1] / on.size, on.size, "ruler offset free for both"))

    recs = _pick(data, "cone", "check")
    if recs and res.get("cone"):
        pts = _cone_points(recs)
        a = _cone_wrong(pts, default_cfg.SONAR_HALF_ANGLE_DEG, 0.0, box)
        b = _cone_wrong(pts, cal_cfg.SONAR_HALF_ANGLE_DEG, res["cone"]["shift_cm"], box)
        out.append(_check("sonar hit / no hit wrong", "%", 100.0 * a / len(pts),
                          100.0 * b / len(pts), len(pts), "calibrated also uses the fitted aim offset"))

    lad = res.get("ladder")
    runs = _pick(data, "run", "check", "ladder")
    if runs and lad and meas.get("ladder_edges_cm"):
        errs = ([], [])
        for r in runs:
            pos, sign, t = _edge_positions(stripe_times(r), meas["ladder_edges_cm"])
            if len(t) < EDGES_PER_RUN_MIN:
                continue
            want = pos + sign * lad["inset"] - lad["d0"]
            for k, cfg in enumerate((default_cfg, cal_cfg)):
                ts, x, _, _ = _sim_drive(cfg, r["left"], r["right"], r["max_ms"], 0)
                got = np.interp(want, x, ts, right=np.nan)
                errs[k].extend(np.nan_to_num(got - t, nan=1.0))
        if errs[0]:
            out.append(_check("stripe edge time error", "ms RMS",
                              1000 * math.sqrt(np.mean(np.square(errs[0]))),
                              1000 * math.sqrt(np.mean(np.square(errs[1]))), len(errs[0])))

    runs = _pick(data, "run", "check", "spin")
    if runs and res.get("spin"):
        errs = ([], [])
        for r in runs:
            real = spin_rate(r)
            if real is None:
                continue
            for k, cfg in enumerate((default_cfg, cal_cfg)):
                ts, _, _, th = _sim_drive(cfg, r["left"], r["right"], 2000, 0)
                sim = abs(math.degrees(np.interp(2.0, ts, th) - np.interp(1.0, ts, th)))
                errs[k].append(100.0 * abs(sim - real) / real)
        if errs[0]:
            out.append(_check("spin rate error", "%", np.mean(errs[0]), np.mean(errs[1]), len(errs[0])))

    runs = [r for r in _pick(data, "run", "check", "timed")
            if meas.get("timed", {}).get(r["id"], {}).get("distance_cm")]
    if runs and lad:
        errs = ([], [])
        for r in runs:
            real = float(meas["timed"][r["id"]]["distance_cm"])
            for k, cfg in enumerate((default_cfg, cal_cfg)):
                _, x, y, _ = _sim_drive(cfg, r["left"], r["right"], r["max_ms"])
                errs[k].append(abs(math.hypot(x[-1], y[-1]) - real))
        out.append(_check("distance error", "cm", np.mean(errs[0]), np.mean(errs[1]), len(errs[0]),
                          "timed drive, then brake"))

    squares = [r for r in _pick(data, "sq", "check") if r["status"] == "OK"]
    if squares and lad:
        firmware = dict(NODE_CREEP_CM=DEFAULT.NODE_CREEP_REAL_CM)   # what the robot runs
        sims = []
        for cfg in (default_cfg, cal_cfg):
            rec = compare.twin_script(["F", "F", "R"] * 4, (0, 0), grid_nav.E, 3, 3, (),
                                      cfg.with_(**firmware))
            sims.append([(s.label, s.dur) for s in compare.steps_of(rec)])
        for label, name in (("F", "hop"), ("R", "turn")):
            errs = ([], [])
            for sq in squares:
                for k, sim in enumerate(sims):
                    for i, (cmd, ms) in enumerate(sq["times"]):
                        if cmd == label:
                            got = sim[i][1] if i < len(sim) else 0.0   # twin got lost: full error
                            errs[k].append(abs(got - ms / 1000.0))
            out.append(_check("square: %s time error" % name, "s", np.mean(errs[0]),
                              np.mean(errs[1]), len(errs[0]),
                              "" if len(sims[1]) == 12 else "calibrated twin did not finish the square"))
    return out


# ---------------------------------------------------------------------------
# everything
# ---------------------------------------------------------------------------
def list_problems(data):
    """Things in the files that deserve a second look before trusting a number."""
    out = []
    timed = data.meas.get("timed", {})
    kinds = {r["kind"] for r in data.records}
    if "ir" in kinds and not data.meas.get("tape_width_cm"):
        out.append("no tape_width_cm in measurements.json: 4.5 cm assumed")
    if "cone" in kinds and not data.meas.get("box_width_cm"):
        out.append("no box_width_cm in measurements.json: 8.0 cm assumed")
    for r in data.records:
        if r["kind"] == "run":
            if len(r["events"]) >= MAX_EVENTS:
                out.append("%s: the sensor changed so often that the record is full" % r["id"])
            if r["test"] == "timed":
                m = timed.get(r["id"], {})
                if not m.get("distance_cm") or m.get("right_cm") is None:
                    out.append("%s: no tape measure values in measurements.json" % r["id"])
            if r["test"] == "spin" and spin_rate(r) is None:
                out.append("%s: fewer than 5 tape arms seen, not used" % r["id"])
        elif r["kind"] == "sq" and r["status"] != "OK":
            out.append("%s: the square ended with %s, not used" % (r["id"], r["status"]))
    return out


def settings_problems(records):
    """Robot settings (logged when arming) that are not what the twin assumes."""
    twin_values = dict(NODE_CREEP_CM=DEFAULT.NODE_CREEP_REAL_CM, BRAKE_ON_STOP=1)
    seen, out = set(), []
    for r in records:
        if r["kind"] != "cfg":
            continue
        for k, v in r["values"].items():
            want = twin_values.get(k, getattr(DEFAULT, k, None))
            if want is not None and abs(v - float(want)) > 1e-9 and (k, v) not in seen:
                seen.add((k, v))
                out.append("the robot ran with %s = %g but the twin assumes %g; set them equal and fit again"
                           % (k, v, want))
    return out


def fit_all(data):
    meas = data.meas
    params, noise, detail, missing = {}, {}, {}, []
    warnings = list_problems(data) + settings_problems(data.records)
    width_real = _tape_width(meas)

    ir = fit_ir(_pick(data, "ir", "fit"))
    if ir:
        detail["ir"] = ir
        params["TAPE_W_CM"] = ir["width"]
        params["TAPE_OVERHANG_CM"] = ir["width"] / 2.0          # the real corners are clean
        params["IR_PITCH_CM"] = ir["pitch"]
    else:
        missing.append("tape width and sensor pitch (no IR sweep)")

    cone = fit_cone(_pick(data, "cone", "fit"), float(meas.get("box_width_cm") or 8.0))
    if cone:
        detail["cone"] = cone
        params["SONAR_HALF_ANGLE_DEG"] = cone["half_deg"]
    else:
        missing.append("sonar half angle (needs positions with and without a hit)")

    stats = sonar_stats(_pick(data, "noise", "fit"))
    detail["sonar"] = stats
    for k in ("sonar_sigma_cm", "sonar_miss", "sonar_false_pos"):
        if k in stats:
            noise[k] = stats[k]
        else:
            missing.append(k)

    inset = (width_real - ir["width"]) / 2.0 if ir else 0.25
    ladder = fit_ladder(_pick(data, "run", "fit", "ladder"), meas, inset, warnings)
    if ladder:
        detail["ladder"] = ladder
        params["MOTOR_TAU_S"] = ladder["tau"]
        params["MOTOR_TABLE"] = sorted([p, v] for p, v in ladder["speeds"].items())
    else:
        missing.append("motor lag and wheel speeds (needs stripe runs and ladder_edges_cm in measurements.json)")

    cal_cfg, _ = calibrated.build(params)
    spin = fit_spin(_pick(data, "run", "fit", "spin"), cal_cfg) if ladder else None
    if spin:
        detail["spin"] = spin
        params["TRACK_CM"] = spin["track"]
        if spin["turn_error"] is not None:
            noise["turn_error"] = spin["turn_error"]
    else:
        missing.append("effective track width and turn spread (no spin runs)")

    cal_cfg, _ = calibrated.build(params)
    drift = fit_drift(_pick(data, "run", "fit", "timed"), meas, cal_cfg)
    if drift:
        detail["drift"] = drift
        noise["wheel_imbalance"] = drift["rms"]
    else:
        missing.append("wheel imbalance (needs 3 timed runs with tape measure values)")

    flips = ir_flip_rate([r for r in data.records if r["kind"] == "run" and r["set"] == "fit"])
    if flips is not None:
        noise["ir_flip"] = flips
    else:
        missing.append("ir_flip (no driving runs)")
    missing.append("wheel_slip (cannot be measured without encoders: stays at the assumed value)")

    cal_cfg, _ = calibrated.build(params, noise)
    res = dict(synthetic=data.synthetic, params=params, noise=noise, detail=detail,
               not_measured=missing, warnings=warnings, tape_measured_cm=width_real)
    res["checks"] = run_checks(data, DEFAULT, cal_cfg, detail)
    res["noise_check"] = sonar_stats(_pick(data, "noise", "check"))
    other = [r for r in data.records if r["kind"] == "run" and r["set"] == "check"]
    flips = ir_flip_rate(other)
    if flips is not None:
        res["noise_check"]["ir_flip"] = flips
    return res


def report_md(res):
    head = "# Calibration report"
    if res["synthetic"]:
        head += " (MADE-UP DATA, not the robot)"
    L = [head, ""]
    if res["synthetic"]:
        L += ["**Every number below comes from MADE-UP DATA. It tests the script and says "
              "nothing about the real robot.**", ""]
    p, noise, d = res["params"], res["noise"], res["detail"]
    L += ["## Fitted values (from the fit runs only)", "",
          "| twin value | default | fitted | how sure |", "|---|---|---|---|"]

    def row(name, default, value, sure):
        L.append("| %s | %s | %s | %s |" % (name, default, value, sure))

    if "ir" in d:
        i = d["ir"]
        row("TAPE_W_CM (as the sensors see it)", DEFAULT.TAPE_W_CM, "%.2f" % p["TAPE_W_CM"],
            "equally good from %.2f to %.2f; ruler width %.2f" % (tuple(i["width_range"]) + (res["tape_measured_cm"],)))
        row("TAPE_OVERHANG_CM", DEFAULT.TAPE_OVERHANG_CM, "%.2f" % p["TAPE_OVERHANG_CM"], "half the width: clean corners")
        row("IR_PITCH_CM", DEFAULT.IR_PITCH_CM, "%.2f" % p["IR_PITCH_CM"],
            "%d of %d readings unexplained" % (i["wrong"], i["readings"]))
    if "cone" in d:
        c = d["cone"]
        row("SONAR_HALF_ANGLE_DEG", DEFAULT.SONAR_HALF_ANGLE_DEG, "%.1f" % p["SONAR_HALF_ANGLE_DEG"],
            "equally good from %.1f to %.1f; %d of %d positions unexplained"
            % (c["range_deg"][0], c["range_deg"][1], c["wrong"], c["positions"]))
    if "ladder" in d:
        l = d["ladder"]
        row("MOTOR_TAU_S", DEFAULT.MOTOR_TAU_S, "%.3f" % p["MOTOR_TAU_S"],
            "90%% range %.3f to %.3f; %d runs, fit error %.2f cm RMS"
            % (l["tau_range"][0], l["tau_range"][1], l["runs"], l["rms_cm"]))
    if "spin" in d:
        s = d["spin"]
        row("TRACK_CM (effective, with skid)", DEFAULT.TRACK_CM, "%.2f" % p["TRACK_CM"],
            "spread between runs %.2f; %d runs" % (s["sd"], s["runs"]))
    if "MOTOR_TABLE" in p:
        L += ["", "Wheel speed, cm/s (default = the twin's line through two points):", "",
              "| PWM | " + " | ".join("%d" % q for q, _ in p["MOTOR_TABLE"]) + " |",
              "|---" * (len(p["MOTOR_TABLE"]) + 1) + "|",
              "| default | " + " | ".join("%.1f" % DEFAULT.wheel_speed(q) for q, _ in p["MOTOR_TABLE"]) + " |",
              "| measured | " + " | ".join("%.1f" % v for _, v in p["MOTOR_TABLE"]) + " |"]
        if d["ladder"]["stalled"]:
            L += ["", "No movement seen at PWM %s." % ", ".join(map(str, d["ladder"]["stalled"]))]

    L += ["", "## Noise (twin level 1)", "", "| value | assumed | measured on fit runs | on check runs |",
          "|---|---|---|---|"]
    sonar = d.get("sonar", {})
    for k in NOISE_KEYS:
        shown = "%.4f" % noise[k] if k in noise else "not measured"
        if k == "sonar_miss" and noise.get(k) == 0:
            shown = "0 seen in %d (below about %.3f)" % (sonar["box_pings"], 3.0 / sonar["box_pings"])
        if k == "sonar_false_pos" and noise.get(k) == 0:
            shown = "0 seen in %d (below about %.3f)" % (sonar["false_pings"], 3.0 / sonar["false_pings"])
        chk = res["noise_check"].get(k)
        L.append("| %s | %s | %s | %s |" % (k, getattr(REALISTIC, k), shown, "%.4f" % chk if chk is not None else "-"))
    L.append("| wheel_slip | %s | not measurable | - |" % REALISTIC.wheel_slip)
    if "spin" in d and "turn_error" in noise:
        L += ["", "turn_error is rough: it comes from %d repeats beyond the first of each spin." % d["spin"]["turn_dof"]]

    L += ["", "## Check runs (never used for fitting)", ""]
    if res["checks"]:
        L += ["| what | default twin | calibrated twin | n | verdict | note |", "|---|---|---|---|---|---|"]
        for c in res["checks"]:
            verdict = ("better" if c["calibrated"] < c["default"] - 1e-9 else
                       "same" if abs(c["calibrated"] - c["default"]) <= 1e-9 else "**WORSE**")
            L.append("| %s (%s) | %.2f | %.2f | %d | %s | %s |"
                     % (c["name"], c["unit"], c["default"], c["calibrated"], c["n"], verdict, c["note"]))
    else:
        L.append("No check runs found, so nothing here is confirmed.")

    if res["warnings"]:
        L += ["", "## Runs to look at", ""] + ["* " + w for w in res["warnings"]]

    L += ["", "## Read before using these values", ""]
    if "bias_cm" in sonar:
        L.append("* The sonar reads %+.1f cm against the ruler. The twin has no setting for this." % sonar["bias_cm"])
    if "drift" in d:
        L.append("* Constant left/right bias %+.3f (+ = right wheel faster), spread %.3f. The twin only has a "
                 "random imbalance, so both are folded into wheel_imbalance." % (d["drift"]["bias"], d["drift"]["sd"]))
    if "cone" in d:
        L.append("* Sonar aim: the box pattern is centred %+.1f cm to the side (+ = right)." % d["cone"]["shift_cm"])
    L.append("* The motor lag includes any start delay, and is assumed the same at every PWM and for braking.")
    L += ["* Not measured: %s" % m for m in res["not_measured"]]
    L.append("* The firmware settings (TURN_RATE_DEG_S, FWD_SPEED_CM_S, NODE_CREEP_CM) are not changed by this file.")
    return "\n".join(L) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description="Fit the twin to one calibration session.")
    ap.add_argument("folder", help="folder with cal_log.csv and measurements.json")
    a = ap.parse_args(argv)
    res = fit_all(load(a.folder))
    with open(os.path.join(a.folder, "calibration.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, indent=1)
    text = report_md(res)
    with open(os.path.join(a.folder, "calibration_report.md"), "w", encoding="utf-8") as f:
        f.write(text)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
