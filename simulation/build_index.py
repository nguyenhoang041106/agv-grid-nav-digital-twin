# build_index.py -- real-robot clips: logs -> twin comparisons -> video_index.md
#
#   python simulation/build_index.py                     rebuild video_index.md (and every
#                                                     <ID>_compare.md) from the logs in
#                                                     simulation/results/real_runs/
#   python simulation/build_index.py --note ID "text"    set the notes column of one take
#   python simulation/build_index.py --battery ID "text" set the battery column of one take
#   python simulation/build_index.py --replay ID         make videos/sim/<ID>_replay.mp4: the
#                                                     real_ui.py replay of that take in real
#                                                     time (needs pygame-ce, imageio, imageio-ffmpeg)
#
# A take is found by its log file <ID>_log.txt, ID = <scenario>_t<take>
# (see results/real_runs/video_plan.md). Missions (M...) are compared with the
# twin flying the same layout; the boxes are read from the ID (box_r_c = a box
# on node (r, c), nobox = empty grid). Tests (T...) are test_log.txt files: the
# time of each command is put next to the twin's time for the same commands.
# The notes / battery / report figure columns are kept from the previous
# video_index.md, so the index can be rebuilt at any time. Any text ABOVE the
# line "# Real-robot clips and logs: index" (Drive link, handoff for the
# report) is kept as it is.

import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]

import grid_nav                                   # noqa: E402
import compare                                    # noqa: E402
import telemetry                                  # noqa: E402

RUNS = os.path.join(HERE, "results", "real_runs")
INDEX = os.path.join(RUNS, "video_index.md")
SIM_VIDEOS = os.path.join(os.path.dirname(HERE), "videos", "sim")

S, E = grid_nav.S, grid_nav.E

# ----------------------------------------------------------------------------
# the plan (video_plan.md): scenario, planned takes, priority, set-up
# ----------------------------------------------------------------------------
TESTS = [
    # scenario, commands, start, heading, takes, priority, set-up text
    ("T5_hop", ["F"], (0, 0), S, 1, "MUST", "(0,0) facing S, one F"),
    ("T4_turns", list("LRUU"), (1, 1), S, 1, "MUST", "centre (1,1), L R U U"),
    ("T6_square", list("FFR") * 4, (0, 0), E, 1, "MUST", "(0,0) facing E, (F F R) x4"),
    ("T3_spin", None, (1, 1), S, 1, "OPT", "centre (1,1), self-measured spin speed"),
    ("T4_turns_coast", list("LRUU"), (1, 1), S, 1, "OPT", "as T4_turns, BRAKE_ON_STOP = False (before the fix)"),
    ("T6_square_oldrule", list("FFR") * 4, (0, 0), E, 1, "OPT", "as T6_square, JUNCTION_EDGE_MIN = 0 (before the fix)"),
]
MISSIONS = [
    # scenario, takes, priority, what it shows
    ("M0_nobox", 3, "MUST", "baseline route"),
    ("M1_box_1_0", 3, "MUST", "box on the route: sonar block + replan"),
    ("M2_box_1_1", 3, "MUST", "box off the route is ignored"),
    ("M3_box_1_0_box_1_2", 3, "REC", "two replans"),
    ("M4_box_1_0_box_0_1", 3, "REC", "NO_PATH: robot stops safely"),
]
# take 0 = the Nov 18 runs (logged before filming, no video)
T0 = {
    "M1_box_1_0_t0": ("runA_box_1_0.txt", "runA_compare.md"),
    "M2_box_1_1_t0": ("runB_box_1_1.txt", "runB_compare.md"),
}
KEEP = ("battery", "notes", "report figure")
TITLE = "# Real-robot clips and logs: index"


def layout_of(scenario):
    return {(int(r), int(c)) for r, c in re.findall(r"box_(\d+)_(\d+)", scenario)}


def nodes_txt(nodes):
    return ", ".join("(%d,%d)" % n for n in sorted(nodes)) or "none"


def split_id(take_id):
    m = re.match(r"^(.*)_t(\d+)$", take_id)
    return (m.group(1), int(m.group(2))) if m else (take_id, None)


def log_path(take_id):
    if take_id in T0:
        return os.path.join(RUNS, T0[take_id][0])
    return os.path.join(RUNS, take_id + "_log.txt")


def compare_path(take_id):
    if take_id in T0:
        return os.path.join(RUNS, T0[take_id][1])
    return os.path.join(RUNS, take_id + "_compare.md")


# ----------------------------------------------------------------------------
# missions
# ----------------------------------------------------------------------------
_twin_cache = {}


def twin_mission(scenario):
    if scenario not in _twin_cache:
        import twin
        r = twin.run_mission(layout_of(scenario), (0, 0), S, (2, 2), 3, 3)
        _twin_cache[scenario] = r
    return _twin_cache[scenario]


def mission_take(take_id, write_md=True):
    """-> dict with the real/twin results of one logged mission take, or None."""
    path = log_path(take_id)
    if not os.path.exists(path):
        return None
    scenario, _ = split_id(take_id)
    p = telemetry.load(path)
    if not p.runs:
        return {"error": "no @AGV lines in the log"}
    run = p.runs[-1]
    real, tw, cmp = compare.compare_run(run, layout_of(scenario))
    if write_md and take_id not in T0:
        with open(compare_path(take_id), "w") as f:
            f.write(compare.report_md(cmp, "Real run vs twin prediction: %s" % take_id))
    return {
        "status": cmp.real_status, "cmds": "".join(real.commands) or "-",
        "real_s": real.sim_time, "twin_s": tw.sim_time, "twin_cmds": "".join(tw.commands),
        "twin_status": cmp.twin_status, "identical": cmp.identical,
        "verdict": cmp.verdict(), "cmp": cmp, "warnings": list(run.warnings),
    }


def divergence_txt(m):
    if m["identical"]:
        return "none (%d actions)" % len(m["cmp"].rows)
    return "action %d: %s" % (m["cmp"].diverged_at + 1, m["cmp"].reason)


# ----------------------------------------------------------------------------
# tests (test_log.txt)
# ----------------------------------------------------------------------------
_TOOK = re.compile(r"after\s+(\w)\s+IR\s+(\S+)\s+took\s+(\d+)\s*ms")
_SPIN = re.compile(r"SPIN\s+(\w+)\s+pwm\s+(\d+):\s+([\d.]+)\s+deg/s")


def twin_test(spec):
    scenario, cmds, start, hd = spec[:4]
    if cmds is None:
        return None
    rec = compare.twin_script(cmds, start, hd, 3, 3)
    return [(s.label, s.dur) for s in compare.steps_of(rec) if s.kind == "CMD"]


def test_take(take_id, spec):
    path = log_path(take_id)
    if not os.path.exists(path):
        return None
    txt = open(path, encoding="utf-8", errors="replace").read()
    steps = [(m.group(1), int(m.group(3)) / 1000.0, m.group(2)) for m in _TOOK.finditer(txt)]
    fault = re.search(r"FAULT\s+(\S+)\s+during\s+(\w)", txt)
    spins = [(m.group(1), int(m.group(2)), float(m.group(3))) for m in _SPIN.finditer(txt)]
    planned = spec[1]
    if spins or planned is None:
        status = "done" if spins else "no SPIN lines"
    elif fault:
        status = "FAULT %s during %s (after %d of %d commands)" % (fault.group(1), fault.group(2),
                                                                  len(steps), len(planned))
    elif len(steps) == len(planned):
        status = "all %d commands done" % len(planned)
    else:
        status = "%d of %d commands logged" % (len(steps), len(planned))
    return {"status": status, "steps": steps, "spins": spins}


def times_txt(steps):
    """[(label, s, ...)] -> 'F 1.52, F 1.49, R 0.81' grouped by kind as ranges."""
    if not steps:
        return ""
    out = []
    for k in "FLRU":
        v = [s[1] for s in steps if s[0] == k]
        if not v:
            continue
        if len(v) == 1:
            out.append("%s %.2f" % (k, v[0]))
        elif max(v) - min(v) < 0.005:
            out.append("%s %.2f (n %d)" % (k, v[0], len(v)))
        elif k == "U" and len(v) <= 2:
            out.append("U " + " / ".join("%.2f" % x for x in v))
        else:
            out.append("%s %.2f-%.2f (n %d)" % (k, min(v), max(v), len(v)))
    return ", ".join(out) + " s"


# ----------------------------------------------------------------------------
# the index
# ----------------------------------------------------------------------------
def old_columns():
    """ID -> {column: text} for the columns that are typed in by hand."""
    out = {}
    if not os.path.exists(INDEX):
        return out
    head = None
    for line in open(INDEX, encoding="utf-8"):
        line = line.strip()
        if not line.startswith("|"):
            head = None
            continue
        cells = [c.strip() for c in line.strip("|").split("|")]
        if head is None:
            head = cells
            continue
        if set(line) <= set("|-: "):
            continue
        tid = cells[0].split(" ")[0]
        out.setdefault(tid, {})
        for k in KEEP:
            if k in head and head.index(k) < len(cells):
                out[tid][k] = cells[head.index(k)]
    return out


def all_ids(scenario, takes):
    """Planned take IDs plus any extra takes found on disk."""
    ids = ["%s_t%d" % (scenario, k) for k in range(1, takes + 1)]
    if "%s_t0" % scenario in T0:
        ids.insert(0, "%s_t0" % scenario)
    for f in sorted(os.listdir(RUNS)) if os.path.isdir(RUNS) else ():
        m = re.match(r"^(%s_t\d+)_log\.txt$" % re.escape(scenario), f)
        if m and m.group(1) not in ids:
            ids.append(m.group(1))
    return sorted(ids, key=lambda i: split_id(i)[1])


def _mean_range(v, fmt="%.2f"):
    if not v:
        return ""
    if len(v) == 1:
        return fmt % v[0]
    return (fmt + " (" + fmt + "-" + fmt + ")") % (sum(v) / len(v), min(v), max(v))


def old_header():
    """Text above the index title (Drive link, handoff), kept on every rebuild."""
    if not os.path.exists(INDEX):
        return ""
    txt = open(INDEX, encoding="utf-8").read()
    i = txt.find(TITLE)
    return txt[:i] if i > 0 else ""


def build(notes=None, quiet=False):
    keep = old_columns()
    head = old_header()
    for tid, (k, v) in (notes or {}).items():
        keep.setdefault(tid, {})[k] = v
    col = lambda tid, k: keep.get(tid, {}).get(k, "")    # noqa: E731
    L = [TITLE, "",
         "One row per take. ID = `<scenario>_t<take>` (see video_plan.md and filming_checklist.md). Files:",
         "video `AGV_final\\videos\\real\\<ID>_real.mp4`, log `simulation\\results\\real_runs\\<ID>_log.txt`,",
         "comparison `simulation\\results\\real_runs\\<ID>_compare.md` (missions), replay "
         "`AGV_final\\videos\\sim\\<ID>_replay.mp4` (best take of each scenario).",
         "Grid labels (row, col), row 0 = North = top of the video frame. Missions: start (0,0) facing S, "
         "goal (2,2). Twin = ideal twin (noise 0) with the same boxes.",
         "Take t0 = the Nov 18 runs (logged before filming, no video). \"to film\" = planned, not done yet. "
         "Priority: MUST = core set, REC = strongly recommended, OPT = optional.",
         "This file is rebuilt from the logs by `python simulation/build_index.py`.", ""]
    report = []

    # ---- tests
    L += ["## Tests", "",
          "| ID | priority | status | set-up | result | real times | twin times | battery | notes | report figure |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for spec in TESTS:
        scenario, cmds, _, _, takes, prio, setup = spec
        tw = twin_test(spec)
        tw_txt = times_txt(tw) if tw else "(Nov 18 real: 209 deg/s at PWM 120, 151 at PWM 90)"
        for tid in all_ids(scenario, takes):
            t = test_take(tid, spec)
            if t is None:
                status, result, real = "to film", "", ""
            else:
                status = "logged"
                result = t["status"]
                real = times_txt(t["steps"])
                if t["spins"]:
                    real = "; ".join("%s pwm %d: %.0f deg/s" % s for s in t["spins"])
                report.append((tid, result + ("; " + real if real else "")))
            L.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
                tid, prio, status, setup, result, real, tw_txt, col(tid, "battery"), col(tid, "notes"),
                col(tid, "report figure")))

    # ---- missions
    L += ["", "## Missions", "",
          "| ID | priority | status | boxes | result | commands | real s | twin s | divergence | battery | notes | report figure |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    per_scen = {}
    all_cmp = []
    for scenario, takes, prio, _ in MISSIONS:
        tw = twin_mission(scenario)
        per_scen[scenario] = []
        for tid in all_ids(scenario, takes):
            m = mission_take(tid)
            boxes = nodes_txt(layout_of(scenario))
            if m is None:
                L.append("| %s | %s | to film | %s | | | | %.2f (%s %s) | | %s | %s | %s |" % (
                    tid, prio, boxes, tw.sim_time, compare.status_of(tw), "".join(tw.commands) or "-",
                    col(tid, "battery"), col(tid, "notes"), col(tid, "report figure")))
                continue
            if "error" in m:
                L.append("| %s | %s | log unreadable | %s | %s | | | | | %s | %s | %s |" % (
                    tid, prio, boxes, m["error"], col(tid, "battery"), col(tid, "notes"),
                    col(tid, "report figure")))
                report.append((tid, m["error"]))
                continue
            per_scen[scenario].append(m)
            all_cmp.append(m["cmp"])
            status = "logged (Nov 18, no video)" if tid in T0 else "logged"
            L.append("| %s | %s | %s | %s | %s | %s | %.2f | %.2f | %s | %s | %s | %s |" % (
                tid, prio, status, boxes, m["status"], m["cmds"], m["real_s"], m["twin_s"],
                divergence_txt(m), col(tid, "battery"), col(tid, "notes"), col(tid, "report figure")))
            report.append((tid, "%s %s %.2f s (twin %.2f s), %s" % (
                m["status"], m["cmds"], m["real_s"], m["twin_s"], m["verdict"])))

    # ---- summary
    L += ["", "## Mission summary (all logged takes, t0 included)", "",
          "| scenario | shows | takes logged | real time mean (range) s | twin time s | real / twin | same actions as twin |",
          "|---|---|---|---|---|---|---|"]
    for scenario, _, _, shows in MISSIONS:
        ms = per_scen[scenario]
        tw = twin_mission(scenario)
        rt = [m["real_s"] for m in ms]
        q = ("%.2f" % (sum(rt) / len(rt) / tw.sim_time)) if rt else ""
        L.append("| %s | %s | %d | %s | %.2f | %s | %s |" % (
            scenario, shows, len(ms), _mean_range(rt), tw.sim_time, q,
            ("%d of %d" % (sum(m["identical"] for m in ms), len(ms))) if ms else ""))

    if all_cmp:
        L += ["", "Time per action over the matched actions of all logged missions:", "",
              "| action | n | real mean s | twin mean s | real / twin |", "|---|---|---|---|---|"]
        for k in compare.KINDS:
            rows = [r for c in all_cmp for r in c.matched if r.real.label == k and r.real.known]
            if rows:
                a = sum(r.real.dur for r in rows) / len(rows)
                b = sum(r.twin.dur for r in rows) / len(rows)
                L.append("| %s | %d | %.2f | %.2f | %.2f |" % (k, len(rows), a, b, a / b if b else 0))
        cms = [r.real.cm for c in all_cmp for r in c.matched
               if r.real.kind == "SONAR" and r.real.hit and r.real.cm is not None]
        if cms:
            L += ["", "Sonar reading of a box on the next node (all BLOCKED checks): %s cm, n %d." % (
                _mean_range(cms, "%.1f"), len(cms))]

    with open(INDEX, "w", encoding="utf-8") as f:
        f.write(head + "\n".join(L) + "\n")
    if not quiet:
        for tid, txt in report:
            print("%-28s %s" % (tid, txt))
    return report


# ----------------------------------------------------------------------------
# replay video (real_ui.py drawn frame by frame, real time)
# ----------------------------------------------------------------------------
def make_replay(take_id, out=None, fps=30, hold_start=1.5, hold_end=3.0):
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    import pygame
    import imageio.v2 as imageio
    import numpy as np
    import real_ui

    scenario, _ = split_id(take_id)
    if not scenario.startswith("M"):
        raise SystemExit("replays are made for missions only (tests have no @AGV log): " + take_id)
    path = log_path(take_id)
    out = out or os.path.join(SIM_VIDEOS, take_id + "_replay.mp4")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    pygame.init()
    screen = pygame.display.set_mode((real_ui.W, real_ui.H))
    ui = real_ui.RealUI()
    if not ui.load_file(path, layout_of(scenario)):
        raise SystemExit("cannot load " + path)
    ui.name = take_id
    ui.t = 0.0
    ui.playing = False
    w = imageio.get_writer(out, fps=fps, codec="libx264", quality=None, macro_block_size=1,
                           pixelformat="yuv420p", ffmpeg_params=["-crf", "20", "-preset", "veryfast"])

    def grab():
        ui.draw(screen)
        w.append_data(np.transpose(pygame.surfarray.array3d(screen), (1, 0, 2)))

    for _ in range(int(hold_start * fps)):
        grab()
    ui.playing = True
    while ui.playing:
        ui.update(1.0 / fps)
        grab()
    for _ in range(int(hold_end * fps)):
        ui.update(1.0 / fps)
        grab()
    w.close()
    pygame.quit()
    print("saved", out)
    return out


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Rebuild video_index.md from the real-robot logs.")
    ap.add_argument("--note", nargs=2, action="append", metavar=("ID", "TEXT"))
    ap.add_argument("--battery", nargs=2, action="append", metavar=("ID", "TEXT"))
    ap.add_argument("--figure", nargs=2, action="append", metavar=("ID", "TEXT"))
    ap.add_argument("--replay", nargs="+", metavar="ID", help="make <ID>_replay.mp4 in videos/sim")
    a = ap.parse_args(argv)
    if a.replay:
        for tid in a.replay:
            make_replay(tid)
        return 0
    for key, items in (("notes", a.note), ("battery", a.battery), ("report figure", a.figure)):
        for tid, txt in items or ():
            build(notes={tid: (key, txt.replace("|", "/"))}, quiet=True)
    build()
    return 0


if __name__ == "__main__":
    sys.exit(main())
