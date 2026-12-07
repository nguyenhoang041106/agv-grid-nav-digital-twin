# fleet_experiments.py -- the fleet study -> results/fleet.md, fleet.csv,
# chart_fleet_throughput.png, chart_fleet_wait.png.
#
#   python simulation/fleet_experiments.py                 200 seeds per row (about 3 min on 2 cores)
#   python simulation/fleet_experiments.py --seeds 50      quick version
#   python simulation/fleet_experiments.py --charts        only redraw the PNG charts from fleet.csv
#
# Everything here is SIMULATION. Grid rows use a perfect sonar and the action
# times measured on the digital twin; twin rows use the continuous twins, with
# the assumed noise profile of agv_config.py when the noise level is not 0.

import argparse
import csv
import multiprocessing
import os
import time

import agv_config
import fleet
import fleet_tasks

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(HERE, "results")
COLS = ["study", "scenario", "agvs", "planner", "belief", "allocation", "mode", "noise", "runs",
        "ok_pct", "partial_pct", "deadlock_pct", "other_pct", "collisions", "jobs_done_pct",
        "throughput_per_min", "wait_s", "makespan_s", "steps", "conflicts", "replans",
        "deadlocks_recovered", "rescues", "robot_on_sonar", "plan_ms"]


def one(job):
    study, scen, n, planner, belief, alloc, mode, noise, seed = job
    if scen == "warehouse":
        sc = fleet_tasks.warehouse(n, seed)
    else:                                               # random missions, 6x6 at most
        sc = fleet_tasks.random_scenario(seed * 3, 6, n)
    sim = sc.build(planner=planner, belief=belief, allocation=alloc, mode=mode, seed=seed, cbs_time=0.5,
                   noise=agv_config.noise_level(noise) if noise else None)
    r = sim.run()
    hits = r["collisions"] + len(fleet.check_history(sim.history))
    if mode == "twin":
        hits += sim.backend.body_hits
    return job[:8], (r["status"], hits, r.get("jobs_done", 0), r.get("jobs", 0), r.get("throughput", 0.0),
                     r.get("wait_s", 0.0), r["time_s"], r["steps"], r["conflicts"], r["replans"],
                     r["deadlocks"] + r["livelocks"], r["rescues"], r["robot_blocks"], r["plan_ms"])


def jobs(seeds):
    out = []
    for n in (2, 3, 4, 5, 6):
        for planner in fleet.PLANNERS:
            if planner == "cbs" and n > fleet.CBS_MAX_AGENTS:
                continue
            out += [("scaling", "warehouse", n, planner, "shared", "hungarian", "grid", 0, s) for s in range(seeds)]
    for alloc in ("greedy",):
        for n in (2, 4, 6):
            out += [("allocation", "warehouse", n, "prioritized", "shared", alloc, "grid", 0, s) for s in range(seeds)]
    for n in (4,):
        out += [("belief", "warehouse", n, "prioritized", "private", "hungarian", "grid", 0, s) for s in range(seeds)]
    for planner in fleet.PLANNERS:
        for belief in fleet.BELIEFS:
            out += [("missions", "random <=6x6", 4, planner, belief, "-", "grid", 0, s) for s in range(seeds)]
    few = max(10, seeds // 10)
    for n in (2, 4, 6):
        for noise in (0, 1):
            out += [("twin", "warehouse", n, "prioritized", "shared", "hungarian", "twin", noise, s) for s in range(few)]
    return out


def run(seeds, procs):
    t0 = time.time()
    todo = jobs(seeds)
    with multiprocessing.Pool(procs) as pool:
        done = pool.map(one, todo, chunksize=8)
    groups = {}
    for key, val in done:
        groups.setdefault(key, []).append(val)
    rows = []
    for key in dict.fromkeys(j[:8] for j in todo):
        v = groups[key]
        k = len(v)
        mean = lambda i: sum(x[i] for x in v) / k
        st = [x[0] for x in v]
        pct = lambda name: 100.0 * st.count(name) / k
        total_jobs = sum(x[3] for x in v)
        rows.append(list(key) + [
            k, pct("OK"), pct("PARTIAL"), pct("DEADLOCK"), 100.0 - pct("OK") - pct("PARTIAL") - pct("DEADLOCK"),
            sum(x[1] for x in v), 100.0 * sum(x[2] for x in v) / total_jobs if total_jobs else "",
            mean(4) if total_jobs else "", mean(5) if total_jobs else "", mean(6), mean(7), mean(8), mean(9),
            mean(10), mean(11), mean(12), mean(13)])
    os.makedirs(RESULTS, exist_ok=True)
    with open(os.path.join(RESULTS, "fleet.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        for r in rows:
            w.writerow(["%.3f" % x if isinstance(x, float) else x for x in r])
    write_md(rows, seeds, time.time() - t0)
    return rows


def _fmt(x, d=1):
    return "-" if x == "" else (("%." + str(d) + "f") % x if isinstance(x, float) else str(x))


def write_md(rows, seeds, secs):
    R = [dict(zip(COLS, r)) for r in rows]
    L = ["# Fleet study", "",
         "SIMULATION ONLY. Grid mode = perfect sonar, action times measured on the digital twin. "
         "Twin mode = continuous digital twins; noise 1 is the ASSUMED noise profile of agv_config.py, "
         "not a measurement of the real robot. %d seeds per grid row. Total collisions over all %d runs: **%d**."
         % (seeds, sum(r["runs"] for r in R), sum(r["collisions"] for r in R)), "",
         "Small warehouse = 7x9 grid, shelves known, 2 unknown boxes, 12 jobs (pickup west, drop-off east), "
         "one job released every 2 steps. Throughput = finished jobs per simulated minute until the last "
         "drop-off; wait = release until the load is on the AGV; makespan = until every AGV is back home. "
         "conflicts = conflicts found in the uncoordinated shortest paths, summed over all replans.", ""]

    def table(title, study, cols, heads):
        L.extend(["## " + title, "", "| " + " | ".join(heads) + " |", "|" + "---|" * len(heads)])
        for r in R:
            if r["study"] == study:
                L.append("| " + " | ".join(_fmt(r[c], 2 if c in ("throughput_per_min",) else 1) for c in cols) + " |")
        L.append("")

    table("1. Fleet size and planner (small warehouse, Hungarian allocation, shared belief)", "scaling",
          ["agvs", "planner", "ok_pct", "jobs_done_pct", "throughput_per_min", "wait_s", "makespan_s", "conflicts",
           "replans", "deadlocks_recovered", "plan_ms", "collisions"],
          ["AGVs", "planner", "OK %", "jobs done %", "jobs/min", "wait s", "makespan s", "conflicts",
           "replans", "deadlocks recovered", "planning ms", "collisions"])
    table("2. Greedy-nearest allocation (prioritized planner; compare with the Hungarian rows above)", "allocation",
          ["agvs", "allocation", "ok_pct", "throughput_per_min", "wait_s", "makespan_s", "collisions"],
          ["AGVs", "allocation", "OK %", "jobs/min", "wait s", "makespan s", "collisions"])
    table("3. Private belief maps (4 AGVs, prioritized; compare with the shared row above)", "belief",
          ["agvs", "belief", "ok_pct", "throughput_per_min", "wait_s", "makespan_s", "replans", "collisions"],
          ["AGVs", "belief", "OK %", "jobs/min", "wait s", "makespan s", "replans", "collisions"])
    table("4. Random missions, up to 4 AGVs on grids up to 6x6, up to 25 % obstacles", "missions",
          ["planner", "belief", "ok_pct", "partial_pct", "deadlock_pct", "steps", "deadlocks_recovered", "rescues",
           "collisions"],
          ["planner", "belief", "OK %", "PARTIAL % (a goal is walled in)", "DEADLOCK % (gave up)", "steps",
           "deadlocks recovered", "rescues", "collisions"])
    table("5. The same warehouse on continuous digital twins (prioritized, fewer seeds)", "twin",
          ["agvs", "noise", "runs", "ok_pct", "other_pct", "jobs_done_pct", "throughput_per_min", "makespan_s",
           "robot_on_sonar", "collisions"],
          ["AGVs", "noise level", "runs", "OK %", "LOST / WRONG_NODE / COLLISION %", "jobs done %", "jobs/min",
           "makespan s", "AGV seen on sonar", "collisions (grid + body)"])
    L.append("Charts: `chart_fleet_throughput.png`, `chart_fleet_wait.png` "
             "(redraw with `python simulation/fleet_experiments.py --charts`). Run time %.0f s." % secs)
    with open(os.path.join(RESULTS, "fleet.md"), "w") as f:
        f.write("\n".join(L) + "\n")


def charts():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    with open(os.path.join(RESULTS, "fleet.csv")) as f:
        R = [r for r in csv.DictReader(f) if r["study"] == "scaling"]
    series = (("prioritized", "Prioritized", "#2a78d6"), ("cbs", "CBS (up to 4 AGVs)", "#eb6834"),
              ("independent", "Independent + recovery", "#1baf7a"))
    out = []
    for col, ylabel, title, name in (
            ("throughput_per_min", "finished jobs per minute", "Throughput grows with the fleet, coordination adds more", "chart_fleet_throughput.png"),
            ("wait_s", "seconds from release to pickup", "Jobs wait less with more AGVs", "chart_fleet_wait.png")):
        fig, ax = plt.subplots(figsize=(7.6, 4.4), dpi=140)
        fig.patch.set_facecolor("#fcfcfb")
        ax.set_facecolor("#fcfcfb")
        for key, label, color in series:
            pts = sorted((int(r["agvs"]), float(r[col])) for r in R if r["planner"] == key)
            if not pts:
                continue
            xs, ys = zip(*pts)
            ax.plot(xs, ys, color=color, lw=2, marker="o", ms=6, mec="#fcfcfb", mew=1.5, label=label)
            ax.annotate("%.2f" % ys[-1] if col.startswith("thr") else "%.0f s" % ys[-1], (xs[-1], ys[-1]),
                        xytext=(7, 0), textcoords="offset points", va="center", fontsize=9, color="#3d3d3a")
        ax.set_xticks([2, 3, 4, 5, 6])
        ax.set_xlim(1.8, 6.6)
        ax.set_ylim(bottom=0)
        ax.set_xlabel("AGVs in the small warehouse (7x9 grid, 12 jobs)", color="#5f5e5a")
        ax.set_ylabel(ylabel, color="#5f5e5a")
        ax.set_title(title + "  (simulation)", loc="left", fontsize=11, color="#1a1a19")
        ax.grid(axis="y", color="#e6e4dd", lw=0.8)
        ax.tick_params(colors="#5f5e5a", length=0)
        for s in ("top", "right", "left"):
            ax.spines[s].set_visible(False)
        ax.spines["bottom"].set_color("#c3c2b7")
        ax.legend(frameon=False, fontsize=9, loc="upper left" if col.startswith("thr") else "upper right")
        fig.tight_layout()
        path = os.path.join(RESULTS, name)
        fig.savefig(path)
        plt.close(fig)
        out.append(path)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=200)
    ap.add_argument("--procs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--charts", action="store_true", help="only redraw the charts from results/fleet.csv")
    a = ap.parse_args()
    if not a.charts:
        rows = run(a.seeds, a.procs)
        print(open(os.path.join(RESULTS, "fleet.md")).read())
    for p in charts():
        print("chart:", p)
