# compare.py -- the real run next to what the digital twin predicts.
#
#   predict(run)           fly the SAME mission on the twin: same start, heading,
#                          goal and obstacle layout (default layout = the nodes
#                          the real sonar reported blocked; or pass your own)
#   compare(real, twin)    line the two runs up action by action: command or
#                          sonar check, how long each took (real vs twin), and
#                          the FIRST DIVERGENCE = the first action where the
#                          command or the sonar answer is different
#   report_md / write_csv  the table for the report
#
#   python simulation/compare.py run_log.txt
#   python simulation/compare.py run_log.txt --layout 1,1 2,1 --md out.md --csv out.csv
#
# What a divergence means: until that action the real robot and the twin made
# the same decisions, so the timing columns compare like with like. After it
# they are on different routes and only the outcome is comparable.

import sys

from agv_config import DEFAULT, noise_level
import grid_nav
from node_layer import NodeLayer, NodeFault
from recording import Recording
import telemetry
from telemetry import Step, node_str
import twin as twin_mod

SLOW_ABS_S = 0.15          # a step is flagged when it differs by more than this ...
SLOW_REL = 0.20            # ... and by more than 20 % of the twin's time
KINDS = ("F", "L", "R", "U", "SONAR")


# ---------------------------------------------------------------------------
# twin side
# ---------------------------------------------------------------------------
def twin_script(cmds, start=(0, 0), heading=grid_nav.S, rows=None, cols=None, obstacles=(),
                cfg=DEFAULT, noise=None, seed=0):
    """Run a fixed command list on the twin (what robot_main's test modes
    'hop', 'turns', 'square' do). Returns a Recording with outcome TEST."""
    rows = rows or grid_nav.ROWS
    cols = cols or grid_nav.COLS
    old = grid_nav.ROWS, grid_nav.COLS
    grid_nav.ROWS, grid_nav.COLS = rows, cols
    try:
        rec = Recording("twin", rows, cols, cfg.NODE_SPACING_CM, obstacles, start, heading, start)
        rec.dt = cfg.LOOP_MS / 1000.0
        arena = twin_mod.Arena(cfg, rows, cols, obstacles)
        tw = twin_mod.Twin(cfg, arena, start, heading, noise, seed, rec)

        def on_state(s):
            tw.state = s

        layer = NodeLayer(tw, cfg, start, heading, on_state)
        tw.layer = layer
        rec.frames[0].node, rec.frames[0].heading = start, heading
        rec.outcome, rec.success = telemetry.TEST, True
        try:
            for c in cmds:
                layer.do(c)
                rec.commands.append(c)
                rec.add_event("cmd", c)
        except twin_mod.TwinCrash:
            rec.outcome, rec.success, rec.detail = "CRASH", False, "body hit an obstacle box"
        except NodeFault as e:
            rec.outcome, rec.success, rec.detail = "LOST", False, e.kind
        tw.stop()
        rec.goal = layer.node
        rec.sim_time = tw.t_ms / 1000.0
        rec.odo = tw.odo
        rec.final_xy = (tw.x, tw.y)
        tw.state = 'IDLE' if rec.success else rec.outcome
        for _ in range(25):
            try:
                tw._tick()
            except twin_mod.TwinCrash:
                pass
        rec.add_event("done", rec.outcome)
        rec.belief = set()
        return rec
    finally:
        grid_nav.ROWS, grid_nav.COLS = old


def predict(run, obstacles=None, noise_k=0, seed=0, cfg=DEFAULT, rows=None, cols=None):
    """The twin's prediction for a real run. Returns a twin Recording.
    noise_k = 0 gives the deterministic 'ideal robot' prediction."""
    r0, c0 = run.grid_size()
    rows, cols = rows or r0, cols or c0
    if obstacles is None:
        obstacles = run.blocked
    obstacles = {n for n in obstacles if n != run.start and 0 <= n[0] < rows and 0 <= n[1] < cols}
    noise = noise_level(noise_k) if noise_k else None
    if run.implicit:                                  # test mode: fixed command list
        return twin_script(run.commands, run.start, run.heading, rows, cols, obstacles, cfg, noise, seed)
    return twin_mod.run_mission(obstacles, run.start, run.heading, run.goal, rows, cols, cfg, noise, seed)


def steps_of(rec):
    """The action list of ANY Recording (real ones carry it, twin ones are
    rebuilt from their events)."""
    if hasattr(rec, "steps"):
        return rec.steps
    out = []
    node, hd = rec.start, rec.start_heading
    t = 0.0
    for idx, kind, data in rec.events:
        if kind not in ("cmd", "sonar"):
            continue
        t1 = rec.frames[idx].t if rec.frames else t
        if kind == "cmd":
            node, hd = grid_nav.apply_cmd(node, hd, data)
            out.append(Step("CMD", data, node, hd, None, None, t, t1))
        else:
            out.append(Step("SONAR", "SONAR", data[0], hd, data[1], data[2], t, t1))
        t = t1
    return out


def status_of(rec):
    """A Recording's outcome in the robot's own words (what DONE would say)."""
    o = rec.outcome
    if o in ("ARRIVED", "WRONG_NODE"):
        return grid_nav.ARRIVED
    if o in ("NO_PATH", "FALSE_NO_PATH"):
        return grid_nav.NO_PATH
    if o == "LOST":
        return ("FAULT " + rec.detail).strip()
    return o                                          # TEST, CRASH, CUT_OFF


# ---------------------------------------------------------------------------
# the comparison
# ---------------------------------------------------------------------------
class Row:
    __slots__ = ("i", "real", "twin", "same", "delta", "flag")

    def __init__(self, i, real, twin):
        self.i = i
        self.real = real
        self.twin = twin
        self.same = (real is not None and twin is not None and real.kind == twin.kind
                     and real.label == twin.label and real.hit == twin.hit)
        self.delta = None
        self.flag = ""
        if real is not None and twin is not None and real.known:
            self.delta = real.dur - twin.dur
            if self.same and abs(self.delta) > max(SLOW_ABS_S, SLOW_REL * twin.dur):
                self.flag = "slow" if self.delta > 0 else "fast"


class Comparison:
    def __init__(self, real, twin):
        self.real = real
        self.twin = twin
        rs, ts = steps_of(real), steps_of(twin)
        self.rows = [Row(i, rs[i] if i < len(rs) else None, ts[i] if i < len(ts) else None)
                     for i in range(max(len(rs), len(ts)))]
        self.real_status = status_of(real)
        self.twin_status = status_of(twin)
        self.diverged_at = None       # index of the first different action (None = none)
        self.reason = ""
        for row in self.rows:
            if not row.same:
                self.diverged_at = row.i
                self.reason = self._why(row)
                break
        self.outcome_same = self.real_status == self.twin_status
        if self.diverged_at is None and not self.outcome_same:
            self.diverged_at = len(self.rows)
            self.reason = "same actions, but the real robot ended %s and the twin %s" % (
                self.real_status, self.twin_status)
        self.matched = self.rows[:self.diverged_at] if self.diverged_at is not None else self.rows
        self.stats = self._stats()

    @property
    def identical(self):
        return self.diverged_at is None

    def _why(self, row):
        r, t = row.real, row.twin
        if r is None:
            return "the real run stops here (%s); the twin goes on with: %s" % (self.real_status, t.text())
        if t is None:
            return "the twin stops here (%s); the real robot goes on with: %s" % (self.twin_status, r.text())
        if r.kind == "SONAR" and t.kind == "SONAR":
            return "sonar answer differs at node %s: real %s (%s), twin %s (%s)" % (
                node_str(r.node), "BLOCKED" if r.hit else "clear", _cm(r.cm),
                "BLOCKED" if t.hit else "clear", _cm(t.cm))
        return "different action: real '%s', twin '%s'" % (r.text(), t.text())

    def _stats(self):
        """Per action type over the matched part: n, mean real s, mean twin s, ratio."""
        out = {}
        for k in KINDS:
            rows = [r for r in self.matched if r.real.label == k and r.real.known]
            if rows:
                a = sum(r.real.dur for r in rows) / len(rows)
                b = sum(r.twin.dur for r in rows) / len(rows)
                out[k] = (len(rows), a, b, a / b if b > 0 else 0.0)
        rows = [r for r in self.matched if r.real.known]
        a, b = sum(r.real.dur for r in rows), sum(r.twin.dur for r in rows)
        out["ALL"] = (len(rows), a, b, a / b if b > 0 else 0.0)
        return out

    def sonar_cm(self):
        """(node, real cm, twin cm) for matched checks where both saw the box."""
        return [(r.real.node, r.real.cm, r.twin.cm) for r in self.matched
                if r.real.kind == "SONAR" and r.real.hit and r.twin.hit]

    def verdict(self):
        if self.identical:
            return "NO DIVERGENCE: %d actions identical, both end %s" % (len(self.rows), self.real_status)
        return "FIRST DIVERGENCE at action %d: %s" % (self.diverged_at + 1, self.reason)

    def hints(self):
        """Plain-language calibration hints from the timing ratios."""
        out = []
        st = self.stats
        if "F" in st and abs(st["F"][3] - 1) > 0.10:
            out.append("one hop (F) takes %.2f s on the real robot, %.2f s on the twin (x%.2f): "
                       "check FWD_SPEED_CM_S / BASE_PWM in agv_config.py and robot_main.py"
                       % (st["F"][1], st["F"][2], st["F"][3]))
        turns = [st[k] for k in ("L", "R") if k in st]
        if turns:
            a = sum(t[1] * t[0] for t in turns) / sum(t[0] for t in turns)
            b = sum(t[2] * t[0] for t in turns) / sum(t[0] for t in turns)
            if b > 0 and abs(a / b - 1) > 0.15:
                out.append("a 90 deg turn takes %.2f s real, %.2f s twin (x%.2f): check TURN_RATE_DEG_S "
                           "and TURN_SEARCH_PWM" % (a, b, a / b))
        cm = self.sonar_cm()
        if cm:
            d = sum(r - t for _, r, t in cm) / len(cm)
            if abs(d) > 2.0:
                out.append("a box on the next node reads %+.1f cm compared with the twin (mean of %d): "
                           "check SONAR_AHEAD_CM / box size" % (d, len(cm)))
        return out


def _cm(v):
    return "no echo" if v is None or v > 900 else "%.1f cm" % v


def compare(real, twin):
    return Comparison(real, twin)


def compare_run(run, obstacles=None, noise_k=0, seed=0, cfg=DEFAULT):
    """Shortcut: telemetry.Run -> (real Recording, twin Recording, Comparison)."""
    tw = predict(run, obstacles, noise_k, seed, cfg)
    real = telemetry.to_recording(run, cfg, tw.rows, tw.cols, obstacles)
    return real, tw, Comparison(real, tw)


# ---------------------------------------------------------------------------
# output
# ---------------------------------------------------------------------------
def _f(v, fmt="%.2f"):
    return fmt % v if v is not None else ""


def table_rows(cmp):
    """[(n, real text, twin text, real s, twin s, delta s, note)] as strings."""
    out = []
    for r in cmp.rows:
        note = r.flag
        if cmp.diverged_at == r.i:
            note = "FIRST DIVERGENCE"
        elif cmp.diverged_at is not None and r.i > cmp.diverged_at:
            note = "(after divergence)"
        out.append((str(r.i + 1), r.real.text() if r.real else "-", r.twin.text() if r.twin else "-",
                    _f(r.real.dur) if r.real and r.real.known else ("?" if r.real else ""),
                    _f(r.twin.dur) if r.twin else "", _f(r.delta, "%+.2f"), note))
    return out


def report_md(cmp, title="Real run vs twin prediction"):
    real, tw = cmp.real, cmp.twin
    L = ["# " + title, ""]
    L.append("* mission: start %s facing %s, goal %s, grid %dx%d" % (
        node_str(real.start), grid_nav.HEADING_NAMES[real.start_heading], node_str(real.goal),
        real.rows, real.cols))
    L.append("* twin layout: %s" % (", ".join(node_str(n) for n in sorted(tw.obstacles)) or "no obstacles"))
    L.append("* real: %s, %s, %.2f s" % (cmp.real_status, "".join(real.commands) or "-", real.sim_time))
    L.append("* twin: %s, %s, %.2f s" % (cmp.twin_status, "".join(tw.commands) or "-", tw.sim_time))
    L.append("* **%s**" % cmp.verdict())
    L += ["", "| # | real | twin | real s | twin s | diff s | note |", "|---|---|---|---|---|---|---|"]
    for row in table_rows(cmp):
        L.append("| " + " | ".join(row) + " |")
    L += ["", "Timing over the %d matched actions:" % len(cmp.matched), "",
          "| action | n | real mean s | twin mean s | real / twin |", "|---|---|---|---|---|"]
    for k in KINDS + ("ALL",):
        if k in cmp.stats:
            n, a, b, q = cmp.stats[k]
            L.append("| %s | %d | %.2f | %.2f | %.2f |" % ("total" if k == "ALL" else k, n, a, b, q))
    for h in cmp.hints():
        L.append("")
        L.append("* hint: " + h)
    return "\n".join(L) + "\n"


def write_csv(cmp, path):
    import csv
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["n", "real", "twin", "real_s", "twin_s", "diff_s", "note"])
        for row in table_rows(cmp):
            w.writerow(row)


def parse_layout(items):
    """['1,1', '2,1'] or ['1,1 2,1'] -> set of nodes."""
    out = set()
    for it in items or ():
        for part in it.replace(";", " ").split():
            out.add(telemetry._node(part))
    return out


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Compare a real AGV run with the twin's prediction.")
    ap.add_argument("log", help="run_log.txt")
    ap.add_argument("--run", type=int, default=0, help="which run in the file (1 = first, default = last)")
    ap.add_argument("--layout", nargs="*", help="obstacle nodes for the twin, e.g. 1,1 2,1 "
                    "(default: the nodes the real sonar reported blocked; give no nodes for an empty grid)")
    ap.add_argument("--noise", type=int, default=0, help="twin noise level (0 = ideal)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--md", help="write the report as markdown")
    ap.add_argument("--csv", help="write the table as CSV")
    a = ap.parse_args(argv)
    p = telemetry.load(a.log)
    if not p.runs:
        print("no runs found in", a.log)
        return 2
    if not 0 <= a.run <= len(p.runs):
        print("no run %d in %s: it has %d" % (a.run, a.log, len(p.runs)))
        return 2
    run = p.runs[a.run - 1] if a.run else p.runs[-1]
    layout = parse_layout(a.layout) if a.layout is not None else None
    real, tw, cmp = compare_run(run, layout, a.noise, a.seed)
    text = report_md(cmp)
    print(text)
    for msg in run.warnings:
        print("WARNING", msg)
    if a.md:
        with open(a.md, "w") as f:
            f.write(text)
    if a.csv:
        write_csv(cmp, a.csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
