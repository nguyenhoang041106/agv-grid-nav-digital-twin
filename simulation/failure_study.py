# failure_study.py -- Monte Carlo: mission success rate vs noise level.
#
#   python failure_study.py                 full study (tables + PNG chart)
#   python failure_study.py --missions 50   quicker
#
# Every mission = random obstacle layout + random start heading on the 3x3 grid,
# driven by the continuous twin through grid_nav.navigate(). "Success" means the
# robot's verdict matches the ground truth: it physically stands on the goal, or
# it correctly reports NO_PATH when the goal really is unreachable.
#
# Writes results/success_vs_noise.md, .csv and .png next to this file.

import argparse
import os
import random
import time
from multiprocessing import Pool

from agv_config import DEFAULT, NOISE_FIELDS, Noise, REALISTIC
import grid_nav
import sim_core
import twin

OUTCOMES = ("ARRIVED", "NO_PATH", "FALSE_NO_PATH", "CRASH", "LOST", "WRONG_NODE")
HERE = os.path.dirname(os.path.abspath(__file__))


def layout(seed, rows=3, cols=3):
    """Deterministic mission #seed: 0-3 obstacles, corner to corner."""
    rng = random.Random(seed * 7919 + 1)
    old = grid_nav.ROWS, grid_nav.COLS
    grid_nav.ROWS, grid_nav.COLS = rows, cols
    try:
        obs = sim_core.random_obstacles(rng.randint(0, 3), (0, 0), seed)
    finally:
        grid_nav.ROWS, grid_nav.COLS = old
    return obs, rng.choice((grid_nav.E, grid_nav.S))


def _one(args):
    seed, noise, cfg_kw = args
    obs, heading = layout(seed)
    cfg = DEFAULT.with_(**cfg_kw) if cfg_kw else DEFAULT
    r = twin.run_mission(obs, (0, 0), heading, (2, 2), 3, 3, cfg, noise, seed, record=False)
    return r.outcome, r.success, r.sim_time, len(r.commands), r.detail


def batch(noise, missions, pool, cfg_kw=None):
    res = pool.map(_one, [(s, noise, cfg_kw) for s in range(missions)], chunksize=8)
    row = {o: 0 for o in OUTCOMES}
    ok = 0
    t_ok = []
    for outcome, success, t, ncmd, _ in res:
        row[outcome] += 1
        ok += success
        if success and outcome == "ARRIVED":
            t_ok.append(t)
    row["success"] = 100.0 * ok / missions
    row["mean_time"] = sum(t_ok) / len(t_ok) if t_ok else float("nan")
    return row


def table(title, labels, rows, missions):
    lines = ["### " + title, "",
             "| %s | success %% | arrived | correct no-path | false no-path | crash | lost | wrong node | mean time (s) |" % labels[0],
             "|---|---|---|---|---|---|---|---|---|"]
    for name, r in rows:
        lines.append(("| %s | **%.1f** | %d | %d | %d | %d | %d | %d | %.1f |" % (
            name, r["success"], r["ARRIVED"], r["NO_PATH"], r["FALSE_NO_PATH"],
            r["CRASH"], r["LOST"], r["WRONG_NODE"], r["mean_time"])).replace("nan", "-"))
    lines.append("")
    lines.append("(%d missions per row)" % missions)
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--missions", type=int, default=300)
    ap.add_argument("--levels", default="0,0.5,1,2,3,4,6")
    ap.add_argument("--out", default=os.path.join(HERE, "results"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    levels = [float(x) for x in a.levels.split(",")]
    t0 = time.time()
    with Pool() as pool:
        main_rows = [("%g" % k, batch(REALISTIC.scaled(k), a.missions, pool)) for k in levels]
        # one failure source at a time, each at 4x its realistic value
        single = []
        for f in NOISE_FIELDS:
            n = Noise(**{f: getattr(REALISTIC, f) * 4})
            single.append(("%s = %g" % (f, getattr(n, f)), batch(n, a.missions, pool)))
        # the junction rule: >=3 (as first specified) vs >=4, at realistic noise
        junc = [(">= %d sensors" % k, batch(REALISTIC, a.missions, pool, {"JUNCTION_MIN_SENSORS": k}))
                for k in (3, 4, 5)]
    md = "\n\n".join([
        "# Mission success rate vs noise (digital twin, 3x3 grid)",
        "Level 1 = realistic profile: " + ", ".join("%s=%g" % (f, getattr(REALISTIC, f)) for f in NOISE_FIELDS)
        + ". Level k multiplies every value by k.",
        table("All noise sources together", ("noise level",), main_rows, a.missions),
        table("One source at a time (4x realistic)", ("source",), single, a.missions),
        table("Junction rule at noise level 1", ("junction rule",), junc, a.missions),
    ]) + "\n"
    with open(os.path.join(a.out, "success_vs_noise.md"), "w") as f:
        f.write(md)
    with open(os.path.join(a.out, "success_vs_noise.csv"), "w") as f:
        f.write("table,row,success_pct," + ",".join(OUTCOMES) + ",mean_time_s\n")
        for tname, rows in (("level", main_rows), ("single", single), ("junction", junc)):
            for name, r in rows:
                f.write("%s,%s,%.2f,%s,%.2f\n" % (tname, name, r["success"],
                        ",".join(str(r[o]) for o in OUTCOMES), r["mean_time"]))
    print(md)
    print("%.0f s wall time" % (time.time() - t0))
    try:
        chart(levels, main_rows, a.missions, os.path.join(a.out, "success_vs_noise.png"))
    except ImportError:
        print("(matplotlib not installed: no PNG chart)")


def chart(levels, rows, missions, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 4.5), dpi=140)
    x = range(len(levels))
    parts = [("success", "#2a9d5c", [r["success"] * missions / 100.0 for _, r in rows]),
             ("false no-path", "#e9a23b", [r["FALSE_NO_PATH"] for _, r in rows]),
             ("lost", "#7b61c9", [r["LOST"] + r["WRONG_NODE"] for _, r in rows]),
             ("crash", "#d6453d", [r["CRASH"] for _, r in rows])]
    bottom = [0.0] * len(levels)
    for name, col, vals in parts:
        pct = [100.0 * v / missions for v in vals]
        ax.bar(x, pct, bottom=bottom, color=col, label=name, width=0.62)
        bottom = [b + p for b, p in zip(bottom, pct)]
    for i, (_, r) in enumerate(rows):
        ax.text(i, 101, "%.0f%%" % r["success"], ha="center", fontsize=9)
    ax.set_xticks(list(x), ["%g" % k for k in levels])
    ax.set_xlabel("noise level (1 = realistic)")
    ax.set_ylabel("missions (%)")
    ax.set_ylim(0, 110)
    ax.set_title("AGV digital twin: mission outcome vs noise (%d missions each)" % missions)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), frameon=False, ncol=4, fontsize=9)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    fig.tight_layout()
    fig.savefig(path)
    print("chart:", path)


if __name__ == "__main__":
    main()
