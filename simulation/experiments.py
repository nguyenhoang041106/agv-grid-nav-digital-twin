# experiments.py -- the big study. Everything here is SIMULATION.
#
#   python experiments.py                      all sections, 1000 seeds each
#   python experiments.py --seeds 100          quicker
#   python experiments.py --only planners_grid,explore
#   python experiments.py --charts             only redraw the PNG charts from the CSVs
#
# Sections (tables -> results/<name>.md + .csv, charts -> results/*.png):
#   planners_grid   BFS / A* / D* Lite / TIME, grid mode, 3x3 .. 25x25, 6 map types
#   planners_twin   the same planners on the continuous twin, 3x3 .. 5x5, noise level 1
#   threshold       sonar threshold x pings per check (twin 3x3, noise level 2)
#   beliefs         single check / 2-of-3 / log-odds / expiry (twin 3x3, noise 1, 2, 4)
#   dynamic         moving obstacles: grid_nav vs proposed retry diff vs navigate_plus
#   explore         explore-then-run vs direct navigation
#
# Grid mode has a perfect sonar and a time model whose action times are measured
# on the twin. Twin mode uses the ASSUMED noise profile of agv_config (level 1 =
# my estimate of a normal lab floor, not a measurement of the real robot).

import argparse
import csv
import os
import time
from multiprocessing import Pool

from agv_config import DEFAULT, noise_level
import grid_nav
import missions as M
import planners
import worlds

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results")
PLAN4 = ("bfs", "astar", "dstar", "time")
GRID_SIZES = (3, 5, 8, 12, 16, 20, 25)
TWIN_SIZES = (3, 4, 5)
RANDOM = ("random 10%", "random 20%", "random 30%")
STRUCT = ("wall+gap", "corridors", "rooms")


def heading_for(seed):
    return grid_nav.S if seed % 2 else grid_nav.E


def tup(o):
    return (o.outcome, o.success, o.moves, o.opt_moves, o.time, o.opt_time, o.plans, o.sonar,
            o.expansions, o.runtime, o.t_explore, o.t_run)


# ------------------------------------------------------------------ workers
def w_planners(a):
    mode, size, mapname, seed, level = a
    obs = worlds.MAPS[mapname](size, size, seed)
    out = []
    for p in PLAN4:
        sp = M.Spec(size, size, obs, heading=heading_for(seed), planner=p,
                    noise=noise_level(level), seed=seed)
        out.append(tup(M.run(sp, mode)))
    return out


def w_threshold(a):
    thr, pings, level, seed = a
    obs = worlds.random_map(3, 3, seed, (seed % 4) / 9.0)        # 0..3 obstacles
    cfg = DEFAULT.with_(SONAR_BLOCK_CM=thr, SONAR_SAMPLES=pings)
    sp = M.Spec(3, 3, obs, heading=heading_for(seed), planner="gridnav",
                noise=noise_level(level), seed=seed, cfg=cfg)
    return tup(M.run_twin(sp))


BELIEFS = (
    ("single check", dict(belief="single")),
    ("2-of-3", dict(belief="nofm")),
    ("log-odds", dict(belief="logodds")),
    ("single + expiry 20 s + patience 2", dict(belief="single", expiry_s=20.0, patience=2)),
    ("log-odds + half-life 20 s + patience 2", dict(belief="logodds", expiry_s=20.0, patience=2)),
)


def w_beliefs(a):
    level, seed = a
    obs = worlds.random_map(3, 3, seed, (seed % 4) / 9.0)
    out = []
    for _, kw in BELIEFS:
        sp = M.Spec(3, 3, obs, heading=heading_for(seed), planner="dstar",
                    noise=noise_level(level), seed=seed, **kw)
        out.append(tup(M.run_twin(sp)))
    return out


DYN_WORLDS = (
    ("walkers", dict(walkers=None, p_move=0.5)),                 # walkers=None -> half of the obstacles
    ("appear/disappear", dict(walkers=0, p_flicker=0.5)),
    ("both", dict(walkers=None, p_move=0.5, p_flicker=0.5)),
)
DYN_NAVS = (
    ("grid_nav.navigate (unchanged)", dict(planner="gridnav")),
    ("grid_nav + proposed retry diff (3)", dict(planner="gridnav", retries=3)),
    ("navigate_plus (D* Lite, expiry 45 s, patience 3)", dict(planner="dstar", expiry_s=45.0, patience=3)),
)


def w_dynamic(a):
    mode, size, wi, seed = a
    obs = worlds.random_map(size, size, seed, 0.2) - {(size - 1, size - 1)}
    dyn = dict(DYN_WORLDS[wi][1])
    if dyn.get("walkers", 0) is None:
        dyn["walkers"] = len(obs) // 2
    out = []
    for _, kw in DYN_NAVS:
        sp = M.Spec(size, size, obs, heading=heading_for(seed), seed=seed, dynamics=dyn, **kw)
        out.append(tup(M.run(sp, mode)))
    return out


def w_explore(a):
    mode, size, mapname, seed = a
    obs = worlds.MAPS[mapname](size, size, seed)
    out = []
    for p in ("time", "explore"):
        sp = M.Spec(size, size, obs, heading=heading_for(seed), planner=p, seed=seed)
        out.append(tup(M.run(sp, mode)))
    return out


# ------------------------------------------------------------------ aggregation
def mean(v):
    v = [x for x in v if x is not None]
    return sum(v) / len(v) if v else float("nan")


def agg(rows):
    n = len(rows)
    arr = [r for r in rows if r[0] == "ARRIVED"]
    pct = lambda k: 100.0 * sum(1 for r in rows if r[0] == k) / n
    return {
        "n": n,
        "success_pct": 100.0 * sum(1 for r in rows if r[1]) / n,
        "arrived_pct": pct("ARRIVED"), "correct_nopath_pct": pct("NO_PATH"),
        "false_nopath_pct": pct("FALSE_NO_PATH"), "crash_pct": pct("CRASH"),
        "lost_pct": pct("LOST") + pct("WRONG_NODE"),
        "moves": mean([r[2] for r in arr]),
        "moves_vs_opt": mean([r[2] / r[3] for r in arr if r[3]]),
        "time_s": mean([r[4] for r in arr]),
        "time_vs_opt": mean([r[4] / r[5] for r in arr if r[5]]),
        "plan_calls": mean([r[6] for r in rows]),
        "sonar_checks": mean([r[7] for r in rows]),
        "expansions": mean([r[8] for r in rows]),
        "planner_ms": 1000.0 * mean([r[9] for r in rows]),
    }


def fmt(v):
    if isinstance(v, float):
        if v != v:
            return "-"
        return "%.1f" % v if abs(v) >= 100 else ("%.2f" % v if abs(v) < 10 else "%.1f" % v)
    return str(v)


def write(name, title, notes, keys, cols, rows):
    """rows: list of (key tuple, agg dict). Writes results/<name>.md and .csv."""
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name + ".csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(list(keys) + list(cols))
        for k, a in rows:
            w.writerow(list(k) + [("%.4f" % a[c] if isinstance(a[c], float) else a[c]) for c in cols])
    lines = ["# " + title, "", notes, "", "| " + " | ".join(list(keys) + [c.replace("_", " ") for c in cols]) + " |",
             "|" + "---|" * (len(keys) + len(cols))]
    for k, a in rows:
        lines.append("| " + " | ".join([str(x) for x in k] + [fmt(a[c]) for c in cols]) + " |")
    with open(os.path.join(OUT, name + ".md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("wrote results/%s.md (%d rows)" % (name, len(rows)))


SIM_NOTE = "SIMULATION ONLY."
GRID_NOTE = (SIM_NOTE + " Grid mode: perfect sonar, action times from the time model measured on the "
             "twin (F %.2f s, 90 deg %.2f s, 180 deg %.2f s, sonar check %.2f s).")
TWIN_NOTE = (SIM_NOTE + " Twin mode under the ASSUMED noise profile of agv_config.py "
             "(level 1 = estimate of a normal lab floor, not measured on the real robot).")


# ------------------------------------------------------------------ sections
def sec_planners(pool, seeds, mode):
    sizes = GRID_SIZES if mode == "grid" else TWIN_SIZES
    level = 0 if mode == "grid" else 1
    rows = []
    for size in sizes:
        maps = RANDOM + (STRUCT if size >= 5 else ())
        for m in maps:
            res = pool.map(w_planners, [(mode, size, m, s, level) for s in range(seeds)], chunksize=16)
            for i, p in enumerate(PLAN4):
                rows.append((("%dx%d" % (size, size), m, M.PLANNER_LABEL[p]), agg([r[i] for r in res])))
            print("  %s %dx%d %s" % (mode, size, size, m), flush=True)
    c = planners.measure_costs()
    cols = ["success_pct", "arrived_pct", "correct_nopath_pct"]
    if mode == "twin":
        cols += ["false_nopath_pct", "crash_pct", "lost_pct"]
    cols += ["moves_vs_opt", "time_vs_opt", "plan_calls", "sonar_checks", "time_s", "expansions", "planner_ms"]
    note = (GRID_NOTE % (c.F, c.T90, c.T180, c.SONAR)) if mode == "grid" else TWIN_NOTE + " Noise level 1."
    note += (" %d seeds per row. moves vs opt / time vs opt = ratio to the best route with the FULL map known "
             "(arrived missions only). BFS replans at every node like grid_nav.navigate; the others replan "
             "only when the belief changes. planner ms = total planning time per mission on this PC." % seeds)
    write("planners_" + mode, "Planners, %s mode" % mode, note, ("grid", "map", "planner"), cols, rows)


def sec_threshold(pool, seeds):
    rows = []
    for pings in (1, 3, 5):
        for thr in (14, 18, 20, 22, 27, 35, 45, 52, 60):
            res = pool.map(w_threshold, [(thr, pings, 2, s) for s in range(seeds)], chunksize=16)
            rows.append(((pings, thr), agg(res)))
        print("  threshold pings=%d" % pings, flush=True)
    write("sensing_threshold", "Sonar threshold x pings per check (twin, 3x3)",
          TWIN_NOTE + " Noise level 2 (4 %% misses, 4 %% phantom echoes, 1 cm range noise). %d seeds per row. "
          "grid_nav.navigate, single check. The box face is 19.65 cm from the sonar; a box two nodes away is "
          "at 49.65 cm." % seeds,
          ("pings", "threshold_cm"),
          ["success_pct", "false_nopath_pct", "crash_pct", "lost_pct", "sonar_checks", "time_s"], rows)


def sec_beliefs(pool, seeds):
    rows = []
    for level in (1, 2, 4):
        res = pool.map(w_beliefs, [(level, s) for s in range(seeds)], chunksize=16)
        for i, (name, _) in enumerate(BELIEFS):
            rows.append(((level, name), agg([r[i] for r in res])))
        print("  beliefs level %g" % level, flush=True)
    write("sensing_models", "Belief models under sonar noise (twin, 3x3)",
          TWIN_NOTE + " %d seeds per row, D* Lite planner through navigate_plus. One check = one "
          "blocked_ahead() = median of 3 pings." % seeds,
          ("noise_level", "belief_model"),
          ["success_pct", "false_nopath_pct", "crash_pct", "lost_pct", "sonar_checks", "time_s"], rows)


def sec_dynamic(pool, seeds):
    rows = []
    for mode, size in (("grid", 5), ("grid", 8), ("grid", 12), ("twin", 5)):
        for wi, (wname, _) in enumerate(DYN_WORLDS):
            res = pool.map(w_dynamic, [(mode, size, wi, s) for s in range(seeds)], chunksize=16)
            for i, (nname, _) in enumerate(DYN_NAVS):
                rows.append(((mode, "%dx%d" % (size, size), wname, nname), agg([r[i] for r in res])))
        print("  dynamic %s %d" % (mode, size), flush=True)
    write("dynamic", "Dynamic world: obstacles move, appear and disappear between hops",
          SIM_NOTE + " 20 %% obstacles, goal never blocked, no sonar noise. walkers = half of the obstacles "
          "wander (50 %% per tick); appear/disappear = 50 %% per tick that one obstacle vanishes or comes back. "
          "%d seeds per row. success = arrived, or NO_PATH while the goal really is cut off at the end." % seeds,
          ("mode", "grid", "world", "navigator"),
          ["success_pct", "arrived_pct", "false_nopath_pct", "crash_pct", "moves", "time_s", "sonar_checks"], rows)


def sec_explore(pool, seeds):
    rows = []
    cfgs = [("grid", s, m) for s in (3, 5, 8, 12) for m in (("random 20%",) if s == 3 else ("random 20%", "rooms"))]
    cfgs += [("twin", 3, "random 20%"), ("twin", 5, "random 20%")]
    for mode, size, m in cfgs:
        res = pool.map(w_explore, [(mode, size, m, s) for s in range(seeds)], chunksize=16)
        both = [r for r in res if r[0][0] == "ARRIVED" and r[1][0] == "ARRIVED"]
        direct = mean([r[0][4] for r in both])
        t_exp = mean([r[1][10] for r in both])
        t_run = mean([r[1][11] for r in both])
        gain = direct - t_run
        rows.append(((mode, "%dx%d" % (size, size), m), {
            "n_arrived": len(both),
            "explore_success_pct": 100.0 * sum(1 for r in res if r[1][1]) / len(res),
            "direct_s": direct, "explore_s": t_exp, "run_s": t_run, "explore_plus_run_s": t_exp + t_run,
            "total_vs_direct": (t_exp + t_run) / direct,
            "run_vs_direct": t_run / direct,
            "break_even_runs": t_exp / gain if gain > 1e-9 else float("nan"),
            "explore_moves": mean([r[1][2] for r in both]), "direct_moves": mean([r[0][2] for r in both]),
        }))
        print("  explore %s %d %s" % (mode, size, m), flush=True)
    write("explore", "Exploration mode: map everything, return, then run the optimal route",
          SIM_NOTE + " direct = TIME planner with unknown obstacles. explore = sense all reachable nodes and "
          "drive back to the start. run = time-optimal route on the finished map without sonar checks. "
          "break-even runs = how many later runs it takes before mapping pays off. Means over missions "
          "where both arrive; %d seeds per row. Twin rows: no noise." % seeds,
          ("mode", "grid", "map"),
          ["n_arrived", "explore_success_pct", "direct_s", "explore_s", "run_s", "explore_plus_run_s",
           "total_vs_direct", "run_vs_direct", "break_even_runs", "direct_moves", "explore_moves"], rows)


# ------------------------------------------------------------------ charts
SURF, INK, INK2, GRIDC = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
SERIES = ("#2a78d6", "#eb6834", "#1baf7a", "#eda100")          # validated categorical order


def _read(name):
    with open(os.path.join(OUT, name + ".csv")) as f:
        return list(csv.DictReader(f))


def _style(ax, title, xlabel, ylabel):
    ax.set_facecolor(SURF)
    ax.set_title(title, color=INK, fontsize=11, loc="left", pad=10)
    ax.set_xlabel(xlabel, color=INK2, fontsize=9)
    ax.set_ylabel(ylabel, color=INK2, fontsize=9)
    ax.tick_params(colors=INK2, labelsize=8, length=0)
    ax.grid(axis="y", color=GRIDC, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRIDC)


def _save(fig, name, note=SIM_NOTE):
    fig.text(0.01, 0.005, note, color=INK2, fontsize=7, ha="left", va="bottom")
    fig.savefig(os.path.join(OUT, name + ".png"), facecolor=SURF)
    print("chart results/%s.png" % name)


def _lines(ax, xs, series, labels, logy=False):
    for k, (ys, lab) in enumerate(zip(series, labels)):
        ax.plot(xs, ys, color=SERIES[k], linewidth=2, marker="o", markersize=6, label=lab,
                markeredgecolor=SURF, markeredgewidth=1.5)
    if logy:
        ax.set_yscale("log")
    ax.figure.canvas.draw()
    # direct labels at the line ends, pushed apart so they never overlap
    ends = sorted(((ax.transData.transform((xs[-1], ys[-1]))[1], k) for k, ys in enumerate(series)))
    prev = None
    for py, k in ends:
        y = py if prev is None else max(py, prev + 13)
        prev = y
        ax.annotate(labels[k], (xs[-1], series[k][-1]), xytext=(9, (y - py) * 72.0 / ax.figure.dpi),
                    textcoords="offset points", color=INK, fontsize=8, va="center")
    ax.legend(frameon=False, fontsize=8, loc="upper left", labelcolor=INK2)


def _bars(ax, groups, series, labels, fmt_="%.2f"):
    n = len(series)
    w = 0.8 / n
    for k, (ys, lab) in enumerate(zip(series, labels)):
        xs = [g + (k - (n - 1) / 2) * w for g in range(len(groups))]
        ax.bar(xs, ys, width=w * 0.86, color=SERIES[k], label=lab)
        for x, y in zip(xs, ys):
            if y == y:
                ax.text(x, y, fmt_ % y, ha="center", va="bottom", fontsize=6.5, color=INK2)
    ax.set_xticks(range(len(groups)), groups)
    ax.legend(frameon=False, fontsize=8, labelcolor=INK2, ncol=n, loc="upper center",
              bbox_to_anchor=(0.5, -0.14))


def charts():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"figure.dpi": 130, "font.family": "DejaVu Sans"})
    labels = [M.PLANNER_LABEL[p] for p in PLAN4]
    have = lambda n: os.path.exists(os.path.join(OUT, n + ".csv"))

    if have("planners_grid"):
        d = _read("planners_grid")
        get = lambda size, m, p, col: float(next(r for r in d if r["grid"] == "%dx%d" % (size, size)
                                                 and r["map"] == m and r["planner"] == p)[col])
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.4), facecolor=SURF)
        for ax, col, ttl, yl in ((axes[0], "expansions", "Nodes expanded per mission (random 20 %)", "expansions (log scale)"),
                                 (axes[1], "planner_ms", "Planning time per mission (random 20 %)", "milliseconds (log scale)")):
            _style(ax, ttl, "grid size (N x N)", yl)
            _lines(ax, list(GRID_SIZES), [[get(s, "random 20%", p, col) for s in GRID_SIZES] for p in labels], labels, True)
            ax.set_xticks(list(GRID_SIZES))
            ax.set_xlim(2, 29.5)
        fig.tight_layout(rect=(0, 0.03, 1, 1))
        _save(fig, "chart_planner_effort")

        maps = list(RANDOM + STRUCT)
        fig, axes = plt.subplots(1, 2, figsize=(12, 4.6), facecolor=SURF)
        for ax, col, ttl in ((axes[0], "moves_vs_opt", "Path length vs optimal, 12x12 (1.00 = best possible)"),
                             (axes[1], "time_vs_opt", "Mission time vs optimal, 12x12 (1.00 = best possible)")):
            _style(ax, ttl, "", "ratio to full-map optimum")
            _bars(ax, maps, [[get(12, m, p, col) for m in maps] for p in labels], labels)
            ax.set_ylim(0.9, None)
        fig.tight_layout(rect=(0, 0.03, 1, 1))
        _save(fig, "chart_length_vs_time")

    if have("planners_twin"):
        d = _read("planners_twin")
        get = lambda size, m, p, col: float(next(r for r in d if r["grid"] == "%dx%d" % (size, size)
                                                 and r["map"] == m and r["planner"] == p)[col])
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.6), facecolor=SURF)
        groups = ["%dx%d" % (s, s) for s in TWIN_SIZES]
        _style(axes[0], "Twin: mission success by planner (random 20 %, noise level 1)", "", "success (%)")
        _bars(axes[0], groups, [[get(s, "random 20%", p, "success_pct") for s in TWIN_SIZES] for p in labels], labels, "%.1f")
        axes[0].set_ylim(90, 101)
        _style(axes[1], "Twin: mean mission time by planner (random 20 %)", "", "seconds")
        _bars(axes[1], groups, [[get(s, "random 20%", p, "time_s") for s in TWIN_SIZES] for p in labels], labels, "%.1f")
        fig.tight_layout(rect=(0, 0.03, 1, 1))
        _save(fig, "chart_twin_planners", TWIN_NOTE)

    if have("sensing_threshold"):
        d = _read("sensing_threshold")
        thr = sorted({int(r["threshold_cm"]) for r in d})
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.4), facecolor=SURF)
        for ax, col, ttl in ((axes[0], "crash_pct", "Crashes vs sonar threshold"),
                             (axes[1], "false_nopath_pct", "False no-path vs sonar threshold")):
            _style(ax, ttl, "threshold (cm); box face at 19.65 cm, next box at 49.65 cm", "missions (%)")
            ser = [[float(next(r for r in d if r["pings"] == str(p) and r["threshold_cm"] == str(t))[col]) for t in thr]
                   for p in (1, 3, 5)]
            _lines(ax, thr, ser, ["1 ping", "3 pings", "5 pings"])
            ax.axvline(27, color=INK2, linewidth=1, linestyle=(0, (3, 3)))
            ax.text(27.6, ax.get_ylim()[1] * 0.93, "27 cm", color=INK2, fontsize=8)
            ax.set_xlim(12, 68)
        fig.tight_layout(rect=(0, 0.03, 1, 1))
        _save(fig, "chart_sensing_threshold", TWIN_NOTE + " Noise level 2.")

    if have("sensing_models"):
        d = _read("sensing_models")
        names = [b[0] for b in BELIEFS][:4]
        fig, axes = plt.subplots(1, 3, figsize=(13, 4.6), facecolor=SURF)
        for ax, col, ttl in ((axes[0], "success_pct", "Success (%)"), (axes[1], "crash_pct", "Crashes (%)"),
                             (axes[2], "false_nopath_pct", "False no-path (%)")):
            _style(ax, ttl + " by belief model", "noise level", "missions (%)")
            ser = [[float(next(r for r in d if r["noise_level"] == str(l) and r["belief_model"] == n)[col])
                    for l in (1, 2, 4)] for n in names]
            _bars(ax, ["1", "2", "4"], ser, ["single", "2-of-3", "log-odds", "single+expiry"], "%.1f")
        axes[0].set_ylim(85, 101)
        fig.tight_layout(rect=(0, 0.03, 1, 1))
        _save(fig, "chart_sensing_models", TWIN_NOTE)

    if have("dynamic"):
        d = _read("dynamic")
        navs = [n[0] for n in DYN_NAVS]
        short = ["grid_nav", "grid_nav + retry diff", "navigate_plus"]
        ws = [w[0] for w in DYN_WORLDS]
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.6), facecolor=SURF)
        for ax, (mode, grid) in zip(axes, (("grid", "8x8"), ("twin", "5x5"))):
            _style(ax, "Dynamic world, %s mode %s: missions that arrive" % (mode, grid), "", "arrived (%)")
            ser = [[float(next(r for r in d if r["mode"] == mode and r["grid"] == grid and r["world"] == w
                               and r["navigator"] == n)["arrived_pct"]) for w in ws] for n in navs]
            _bars(ax, ws, ser, short, "%.1f")
            ax.set_ylim(0, 108)
        fig.tight_layout(rect=(0, 0.03, 1, 1))
        _save(fig, "chart_dynamic")

    if have("explore"):
        d = [r for r in _read("explore") if r["map"] == "random 20%"]
        groups = ["%s %s" % (r["mode"], r["grid"]) for r in d]
        fig, ax = plt.subplots(figsize=(9.5, 4.6), facecolor=SURF)
        _style(ax, "Explore-then-run vs direct navigation (random 20 %)", "", "seconds")
        _bars(ax, groups, [[float(r[c]) for r in d] for c in ("direct_s", "explore_plus_run_s", "run_s")],
              ["direct (unknown map)", "explore + return + run", "run only (map known)"], "%.0f")
        fig.tight_layout(rect=(0, 0.03, 1, 1))
        _save(fig, "chart_explore")


# ------------------------------------------------------------------ main
SECTIONS = ("planners_grid", "planners_twin", "threshold", "beliefs", "dynamic", "explore")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=1000)
    ap.add_argument("--only", default=",".join(SECTIONS))
    ap.add_argument("--charts", action="store_true", help="only redraw charts from the CSV files")
    a = ap.parse_args()
    if not a.charts:
        planners.measure_costs()
        with Pool() as pool:
            for sec in a.only.split(","):
                t0 = time.time()
                print("== %s" % sec, flush=True)
                if sec == "planners_grid":
                    sec_planners(pool, a.seeds, "grid")
                elif sec == "planners_twin":
                    sec_planners(pool, a.seeds, "twin")
                elif sec == "threshold":
                    sec_threshold(pool, a.seeds)
                elif sec == "beliefs":
                    sec_beliefs(pool, a.seeds)
                elif sec == "dynamic":
                    sec_dynamic(pool, a.seeds)
                elif sec == "explore":
                    sec_explore(pool, a.seeds)
                else:
                    raise SystemExit("unknown section " + sec)
                print("   %.0f s" % (time.time() - t0), flush=True)
    try:
        charts()
    except ImportError:
        print("(matplotlib not installed: no charts)")


if __name__ == "__main__":
    main()
