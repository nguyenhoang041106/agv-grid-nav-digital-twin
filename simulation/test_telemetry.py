# test_telemetry.py -- tests of the real-robot bridge:
# telemetry.py, fake_robot.py, compare.py, real_ui.py. No hardware needed:
# the "real robot" is fake_robot.py (the twin printing robot_main's lines).
#
#   python simulation/test_telemetry.py            (about 15 s)
#   python simulation/test_telemetry.py --quick    (fewer random runs)

import itertools
import os
import sys
import tempfile

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import agv_config  # noqa: F401,E402
import grid_nav  # noqa: E402
import compare  # noqa: E402
import fake_robot  # noqa: E402
import telemetry  # noqa: E402
from telemetry import TICKS_PERIOD  # noqa: E402

QUICK = "--quick" in sys.argv
N_PASS = 0
FAILS = []


def check(name, ok, info=""):
    global N_PASS
    if ok:
        N_PASS += 1
    else:
        FAILS.append(name)
        print("FAIL  %s  %s" % (name, info))


def section(s):
    print("-- " + s)


HEADER_EXAMPLE = """@AGV 12345 START 0,0 S 2,2
@AGV 13010 SONAR 1,0 1 19.8
@AGV 15720 CMD F 1,0 S
@AGV 31200 DONE ARRIVED 2,2 E
"""

# ---------------------------------------------------------------------------
section("1 parser: the four example lines from robot_main.py")
p = telemetry.parse_text(HEADER_EXAMPLE)
r = p.runs[0]
check("one run", len(p.runs) == 1 and p.n_events == 4 and not p.bad)
check("start/heading/goal", (r.start, r.heading, r.goal) == ((0, 0), grid_nav.S, (2, 2)))
check("sonar event", r.events[0].kind == "SONAR" and r.events[0].hit and r.events[0].cm == 19.8
      and r.events[0].node == (1, 0))
check("sonar duration 0.665 s", abs(r.events[0].dur - 0.665) < 1e-9)
check("cmd event", r.events[1].cmd == "F" and r.events[1].node == (1, 0) and abs(r.events[1].dur - 2.71) < 1e-9)
check("done", r.status == "ARRIVED" and r.end_node == (2, 2) and r.end_heading == grid_nav.E)
check("duration = last - first stamp", abs(r.duration - (31200 - 12345) / 1000.0) < 1e-9)
check("blocked list", r.blocked == [(1, 0)])
check("example is inconsistent on purpose -> warning", len(r.warnings) == 1, r.warnings)
check("lines() round trip", telemetry.parse_lines(r.lines()).runs[0].lines() == r.lines()
      and r.lines() == HEADER_EXAMPLE.split("\n")[:4])

section("2 parser: junk, prefixes, bad lines")
junk = """MPY: soft reboot
>>> %Run -c $EDITOR_CONTENT
robot_main: TEST_MODE = None
  [12:01:02] @AGV 100 START 0,0 E 0,2
@AGV 300 SONAR 0,1 0 999.0
@AGV banana CMD F 0,1 E
@AGV 1900 CMD X 0,1 E
@AGV 1900 CMD F 0,1 E
@AGV 2050 SONAR 0,2 2 30.0
@AGV 2050 SONAR 0,2 0 999.0\r
@AGV 3600 CMD F 0,2 E
@AGV 3602 DONE WHATEVER 0,2 E
@AGV 3602 DONE ARRIVED 0,2 E
>>> """
p = telemetry.parse_text(junk)
check("junk: one clean run", len(p.runs) == 1 and p.runs[0].status == "ARRIVED" and
      "".join(p.runs[0].commands) == "FF" and not p.runs[0].warnings, p.runs[0].warnings)
check("junk: 4 bad lines reported", len(p.bad) == 4, p.bad)
check("bytes input", telemetry.parse_lines([b"@AGV 5 START 0,0 S 2,2\r\n"]).runs[0].start == (0, 0))
p = telemetry.parse_text("@AGV 10 SONAR 0,1 0 999.0\n@AGV 20 DONE ARRIVED 0,0 S\n")
check("events before START are rejected, not crashed", not p.runs and len(p.bad) == 2)
p = telemetry.parse_text("@AGV 100 START 0,0 S 2,2\n@AGV 900 CMD F 2,0 S\n@AGV 950 SONAR 0,0 0 999\n")
check("wrong pose / wrong sonar node -> 2 warnings", len(p.runs[0].warnings) == 2, p.runs[0].warnings)
check("cut-off run has no status", p.runs[0].status is None and not p.runs[0].complete)

section("3 clock wrap (ticks_ms wraps at 2^30)")
check("ticks_diff", telemetry.ticks_diff(5, TICKS_PERIOD - 5) == 10 and telemetry.ticks_diff(100, 300) == -200)
lines, rec = fake_robot.fake_run(boot_ms=TICKS_PERIOD - 4000, noise_k=0, seed=1)
stamps = [int(ln.split()[1]) for ln in lines]
check("fake log really wraps", any(b < a for a, b in zip(stamps, stamps[1:])))
ref, _ = fake_robot.fake_run(boot_ms=5000, noise_k=0, seed=1)
ra, rb = telemetry.parse_lines(lines).runs[0], telemetry.parse_lines(ref).runs[0]
check("wrapped run = same run", ra.commands == rb.commands and abs(ra.duration - rb.duration) < 0.003
      and not ra.warnings, (ra.duration, rb.duration, ra.warnings))

section("4 fake robot -> parser round trip")
N = 60 if QUICK else 300
bad = 0
outcomes = {}
for seed in range(N):
    obs = fake_robot.random_layout(seed)
    lines, rec = fake_robot.fake_run(obs, noise_k=1, seed=seed)
    p = telemetry.parse_text(fake_robot.thonny_wrap(lines) if seed % 2 else "\n".join(lines))
    outcomes[rec.outcome] = outcomes.get(rec.outcome, 0) + 1
    if len(p.runs) != 1 or p.bad:
        bad += 1
        continue
    r = p.runs[0]
    want_status = compare.status_of(rec)
    if rec.outcome == "CRASH":
        want_status = None
    ok = (r.commands == rec.commands and set(r.blocked) == set(rec.belief) and r.n_sonar == rec.n_sonar
          and r.status == want_status and not r.warnings and (r.start, r.goal) == (rec.start, rec.goal)
          and abs(r.duration - telemetry.ticks_diff(int(lines[-1].split()[1]), int(lines[0].split()[1])) / 1000.0) < 1e-6)
    bad += 0 if ok else 1
check("%d noisy fake runs parse back exactly" % N, bad == 0, "%d wrong" % bad)
print("   twin outcomes of the fake runs:", dict(sorted(outcomes.items())))

section("5 test modes (CMD lines without START / DONE)")
for mode, start, hd in (("hop", (0, 0), grid_nav.S), ("turns", (1, 1), grid_nav.N), ("square", (0, 0), grid_nav.E)):
    lines, rec = fake_robot.fake_test(mode, start, hd, noise_k=0)
    p = telemetry.parse_text(fake_robot.thonny_wrap(lines, mode))
    r = p.runs[0]
    check("%s: implicit TEST run" % mode, len(p.runs) == 1 and r.implicit and r.status == telemetry.TEST
          and r.commands == fake_robot.TEST_SCRIPTS[mode], r.summary())
    check("%s: start pose worked out backwards" % mode, (r.start, r.heading) == (start, hd), (r.start, r.heading))
    check("%s: first duration unknown, rest measured" % mode,
          r.events[0].dur is None and all(e.dur is not None for e in r.events[1:]))
    real, tw, c = compare.compare_run(r)
    check("%s: twin replays the same commands, no divergence" % mode, c.identical and c.real_status == "TEST",
          c.verdict())
two = fake_robot.fake_test("square", noise_k=0)[0] + fake_robot.fake_run(noise_k=0)[0] + \
    fake_robot.fake_test("hop", (0, 0), grid_nav.S, noise_k=0)[0]
p = telemetry.parse_lines(two)
check("test + mission + test in one file -> 3 runs", [r.status for r in p.runs] == ["TEST", "ARRIVED", "TEST"],
      [r.status for r in p.runs])

section("6 Run -> Recording")
lines, rec = fake_robot.fake_run({(1, 1), (2, 1)}, noise_k=1, seed=3)
run = telemetry.parse_lines(lines).runs[0]
R = telemetry.to_recording(run)
ts = [f.t for f in R.frames]
check("frames every 10 ms", all(abs((b - a) - 0.01) < 1e-9 for a, b in zip(ts, ts[1:])))
check("recording metadata", (R.mode, R.rows, R.cols, R.start, R.goal) == ("real", 3, 3, (0, 0), (2, 2))
      and R.outcome == "ARRIVED" and R.success and R.commands == run.commands)
check("obstacles = sonar-reported", set(R.obstacles) == {(1, 1), (2, 1)})
ev = [(i, k, d) for i, k, d in R.events if k in ("cmd", "sonar")]
steps = run.steps()
check("event frames sit at the measured times",
      len(ev) == len(steps) and all(abs(R.frames[i].t - st.t1) <= 0.0051 for (i, _, _), st in zip(ev, steps)))
ok = True
for (i, k, d), st in zip(ev, steps):
    f = R.frames[i]
    if k == "cmd" and (abs(f.x - st.node[1] * 30) > 1e-6 or abs(f.y - st.node[0] * 30) > 1e-6 or f.node != st.node):
        ok = False
check("robot stands on the node when a command ends", ok)
last = R.frames[-1]
check("final pose = goal, odo = 30 cm per hop", (last.x, last.y) == (60.0, 60.0) and
      abs(R.odo - 30.0 * run.commands.count("F")) < 1e-6)
s = R.stats_at(len(R.frames) - 1)
check("stats_at(end)", s["moves"] == run.commands.count("F") and s["sonar"] == run.n_sonar and s["learned"] == 2)
check("belief grows during the replay", R.belief_at(0) == set() and R.belief_at(len(R.frames) - 1) == {(1, 1), (2, 1)})
check("sonar frames carry the reading", any(f.sonar and f.sonar[1] for f in R.frames))
check("states for the timeline", {"FOLLOW", "CREEP", "TURN_BLIND", "TURN_SEARCH", "SETTLE", "SONAR"} <=
      {f.state for f in R.frames})
cut = telemetry.to_recording(telemetry.parse_lines(lines[:9]).runs[0])
check("cut-off log -> CUT_OFF recording", cut.outcome == "CUT_OFF" and not cut.success and len(cut.frames) > 50)
flt = telemetry.parse_text("@AGV 0 START 0,0 S 2,2\n@AGV 150 SONAR 1,0 0 999.0\n@AGV 4400 DONE FAULT HOP_TIMEOUT 0,0 S\n")
Rf = telemetry.to_recording(flt.runs[0])
check("FAULT run", flt.runs[0].fault == "HOP_TIMEOUT" and Rf.outcome == "LOST" and Rf.detail == "HOP_TIMEOUT")
np_lines, np_rec = fake_robot.fake_run({(0, 1), (1, 0)}, noise_k=0)
np_run = telemetry.parse_lines(np_lines).runs[0]
check("NO_PATH run", np_run.status == "NO_PATH" and telemetry.to_recording(np_run).outcome == "NO_PATH"
      and telemetry.to_recording(np_run).success)
check("NO_PATH against an EMPTY entered layout = FALSE_NO_PATH",
      telemetry.to_recording(np_run, obstacles=set()).outcome == "FALSE_NO_PATH")
big_lines, big_rec = fake_robot.fake_run({(1, 1), (2, 3)}, goal=(3, 4), rows=4, cols=5, noise_k=0)
big = telemetry.parse_lines(big_lines).runs[0]
check("4x5 grid is recognised from the log", big.grid_size() == (4, 5) and telemetry.to_recording(big).cols == 5)
check("grid_nav.ROWS/COLS untouched", (grid_nav.ROWS, grid_nav.COLS) == (3, 3))

section("7 compare: ideal fake robot = twin, on all 256 layouts of the 3x3 grid")
nodes = [(r, c) for r in range(3) for c in range(3) if (r, c) != (0, 0)]
layouts = [set(c) for k in range(len(nodes) + 1) for c in itertools.combinations(nodes, k)]
if QUICK:
    layouts = layouts[::4]
bad = 0
worst = 0.0
n_actions = 0
for obs in layouts:
    lines, rec = fake_robot.fake_run(obs, noise_k=0, jitter_ms=0)
    run = telemetry.parse_lines(lines).runs[0]
    for layout in (None, obs):                       # sonar-reported layout, and the true one
        real, tw, c = compare.compare_run(run, layout)
        if layout is None and run.status == "ARRIVED" and not c.identical:
            bad += 1
        if layout is not None and not c.identical:
            bad += 1
        if layout is not None:
            n_actions += len(c.rows)
            for row in c.matched:
                extra = fake_robot.EVENT_OVERHEAD_MS / 1000.0 + (
                    3 * fake_robot._ping_ms(row.real.cm, agv_config.DEFAULT) / 1000.0
                    if row.real.kind == "SONAR" else 0.0)
                if row.i == 0:
                    extra += fake_robot.START_OVERHEAD_MS / 1000.0
                worst = max(worst, abs(row.delta - extra))
check("%d layouts x 2: no divergence" % len(layouts), bad == 0, "%d diverged" % bad)
check("timing differs only by the modelled overhead (< 1.5 ms, the log has whole ms)", worst < 0.0015, "%.4f s" % worst)
print("   %d actions compared, worst unexplained timing error %.2f ms" % (n_actions, worst * 1000))

section("8 compare: divergences are found where they are")
lines, rec = fake_robot.fake_run({(1, 1), (2, 1)}, noise_k=0, jitter_ms=0)
run = telemetry.parse_lines(lines).runs[0]
real, tw, c = compare.compare_run(run, {(1, 1)})                 # twin does not know the box on 2,1
check("missing box -> divergence at the sonar check of 2,1",
      c.diverged_at == 5 and "sonar answer differs at node 2,1" in c.reason and "real BLOCKED" in c.reason, c.verdict())
check("matched part = the 5 actions before", len(c.matched) == 5 and c.stats["ALL"][0] == 5)
real, tw, c = compare.compare_run(run, {(1, 1), (2, 1), (1, 0)})  # twin has an extra box right ahead
check("extra box -> divergence at action 1", c.diverged_at == 0 and "twin BLOCKED" in c.reason, c.verdict())
real, tw, c = compare.compare_run(telemetry.parse_lines(lines[:9]).runs[0], {(1, 1), (2, 1)})
check("log cut off -> 'real run stops here'", c.diverged_at == 8 and "real run stops here" in c.reason, c.verdict())
real, tw, c = compare.compare_run(flt.runs[0], set())
check("FAULT -> divergence, twin goes on", c.diverged_at == 1 and "FAULT HOP_TIMEOUT" in c.reason, c.verdict())
real, tw, c = compare.compare_run(np_run, {(0, 1), (1, 0)})
check("NO_PATH agrees with the twin", c.identical and c.real_status == c.twin_status == "NO_PATH", c.verdict())
slow_lines, _ = fake_robot.fake_run({(1, 1), (2, 1)}, noise_k=0, jitter_ms=0, slow={"F": 1.25})
real, tw, c = compare.compare_run(telemetry.parse_lines(slow_lines).runs[0])
check("robot 25 % slower on F: ratio 1.25, steps flagged, hint given",
      c.identical and abs(c.stats["F"][3] - 1.25) < 0.01 and
      all(r.flag == "slow" for r in c.matched if r.real.label == "F") and
      not any(r.flag for r in c.matched if r.real.label in "LRU") and any("FWD_SPEED" in h for h in c.hints()),
      (c.stats.get("F"), c.hints()))
md = compare.report_md(c)
check("markdown report", "NO DIVERGENCE" in md and "| F | 8 |" in md and md.count("\n| ") >= len(c.rows))

section("9 compare: noisy fake robot vs ideal twin (true layout known)")
N = 60 if QUICK else 300
n_div = n_missed = n_false = 0
kinds = {}
for seed in range(N):
    obs = fake_robot.random_layout(seed)
    lines, rec = fake_robot.fake_run(obs, noise_k=2, seed=seed)
    run = telemetry.parse_lines(lines).runs[0]
    real, tw, c = compare.compare_run(run, obs)
    truth = (rec.commands != tw.commands or compare.status_of(rec) != compare.status_of(tw) or
             [d[1] for i, k, d in rec.events if k == "sonar"] != [d[1] for i, k, d in tw.events if k == "sonar"])
    if c.identical and truth:
        n_missed += 1
    if not c.identical and not truth:
        n_false += 1
    if not c.identical:
        n_div += 1
        key = c.reason.split(":")[0].split(" at node")[0]
        kinds[key] = kinds.get(key, 0) + 1
check("every real difference is flagged, nothing else", n_missed == 0 and n_false == 0, (n_missed, n_false))
print("   %d of %d noisy runs (noise level 2) diverge from the ideal twin: %s" % (n_div, N, kinds))

section("10 live: threads, serial loopback, real-time stream")
lines, rec = fake_robot.fake_run({(1, 1)}, noise_k=0)
src = telemetry.LiveSource(iter(lines))
src.join(5)
check("LiveSource consumes an iterator", src.done and src.poll() == len(lines) and src.poll() == 0
      and src.latest().status == "ARRIVED")
slept = []
got = []
fake_robot.stream(lines, got.append, speed=2.0, sleep=slept.append)
check("stream() keeps the real pauses", got == [ln + "\n" for ln in lines] and
      abs(sum(slept) * 2.0 - telemetry.parse_lines(lines).runs[0].duration) < 1e-6)
try:
    import serial
    ser = serial.serial_for_url("loop://", baudrate=115200, timeout=0.05)
    payload = fake_robot.thonny_wrap(lines).replace("\n", "\r\n").encode()
    state = {"sent": 0}

    def stop():                                       # feed the loopback in small pieces
        if state["sent"] < len(payload):
            ser.write(payload[state["sent"]:state["sent"] + 37])
            state["sent"] += 37
            return False
        return ser.in_waiting == 0
    with tempfile.TemporaryDirectory() as d:
        save = os.path.join(d, "live.txt")
        src = telemetry.LiveSource(telemetry.reader_lines(ser, stop), save)
        src.join(20)
        r = src.latest()
        check("pyserial loopback -> same run", src.done and not src.error and r is not None and
              r.commands == rec.commands and r.status == "ARRIVED", src.error)
        check("live run is saved as a log file", telemetry.load(save).runs[0].lines() == lines)
    ser.close()
    check("list_ports() works", isinstance(telemetry.list_ports(), list))
except ImportError:
    print("   pyserial not installed: serial loopback test skipped")

section("11 command lines")
with tempfile.TemporaryDirectory() as d:
    log = os.path.join(d, "run_log.txt")
    check("fake_robot -o", fake_robot.main(["--obstacles", "1,1", "2,1", "--seed", "5", "-o", log]) == 0
          and os.path.exists(log))
    out = open(os.path.join(d, "o.txt"), "w")
    old = sys.stdout
    sys.stdout = out
    try:
        rc1 = telemetry.main([log])
        rc2 = compare.main([log, "--layout", "1,1", "--md", os.path.join(d, "c.md"), "--csv", os.path.join(d, "c.csv")])
        rc3 = fake_robot.main(["--mode", "turns", "--thonny"])
        rc4 = telemetry.main([os.path.join(d, "nope.txt")])
    finally:
        sys.stdout = old
        out.close()
    txt = open(os.path.join(d, "o.txt")).read()
    check("telemetry.py <log>", rc1 == 0 and "run 1: 0,0 S -> 2,2: ARRIVED" in txt)
    check("compare.py --layout --md --csv", rc2 == 0 and "FIRST DIVERGENCE" in open(os.path.join(d, "c.md")).read()
          and len(open(os.path.join(d, "c.csv")).read().splitlines()) > 5)
    check("fake_robot --mode turns --thonny", rc3 == 0 and "TEST_MODE = turns" in txt)
    check("missing file is reported", rc4 == 2)

    def quiet_compare(run_no):
        old, sys.stdout = sys.stdout, open(os.devnull, "w")
        try:
            return compare.main([log, "--run", run_no])
        except Exception as e:
            return type(e).__name__
        finally:
            sys.stdout.close()
            sys.stdout = old

    got = [quiet_compare("9"), quiet_compare("-1")]
    check("compare.py --run out of range is reported", got == [2, 2], got)

section("12 real_ui (headless)")
try:
    import pygame
    import real_ui
except ImportError as e:
    pygame = None
    print("   pygame not installed: UI test skipped (%s)" % e)
if pygame is not None:
    pygame.init()
    screen = pygame.display.set_mode((real_ui.W, real_ui.H))

    def key(ui, k, mod=0):
        return ui.handle(pygame.event.Event(pygame.KEYDOWN, key=k, mod=mod, unicode=""), screen)

    def nonblank(surf):
        return len({tuple(surf.get_at((x, y)))[:3] for x in range(0, real_ui.W, 40) for y in range(0, real_ui.H, 40)}) > 8

    with tempfile.TemporaryDirectory() as d:
        real_ui.RESULTS = os.path.join(d, "results")
        real_ui.CAPTURES = os.path.join(d, "captures")
        log = os.path.join(d, "run_log.txt")
        lines, rec = fake_robot.fake_run({(1, 1), (2, 1)}, noise_k=0)
        with open(log, "w") as f:
            f.write(fake_robot.thonny_wrap(fake_robot.fake_test("square", noise_k=0)[0], "square"))
            f.write("\n".join(lines) + "\n")
        ui = real_ui.RealUI()
        ui.draw(screen)                                # empty state must not crash
        check("ui loads a file with 2 runs, shows the last", ui.load_file(log) and len(ui.parser.runs) == 2
              and ui.run.status == "ARRIVED" and ui.cmp.identical)
        for _ in range(120):
            ui.update(1 / 60.0)
            ui.draw(screen)
        check("ui plays and draws", abs(ui.t - 2.0) < 1e-6 and nonblank(screen))
        for sync in ("time", "step"):
            ui.sync = sync
            T = ui.total()
            tt = [ui.twin_time(T * k / 400.0) for k in range(401)]
            check("twin clock monotonic and reaches its end (sync %s)" % sync,
                  all(b >= a - 1e-9 for a, b in zip(tt, tt[1:])) and abs(tt[-1] - ui.twin.duration) < 0.02
                  and T >= ui.real.duration - 1e-9, (tt[-1], ui.twin.duration, T))
        ui.sync = "time"
        cx, cy = ui.view_r.node_px((2, 1))
        ui.handle(pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=(int(cx), int(cy))), screen)
        check("click removes the box from the twin layout -> divergence", ui.layout == {(1, 1)} and
              ui.cmp.diverged_at == 5)
        key(ui, pygame.K_d)
        check("D jumps to the divergence", abs(ui.t - ui.rs[5].t0 - 0.02) < 1e-9 and not ui.playing)
        ui.sync = "step"
        check("sync by action: both show action 6", ui.step_at(ui.t_ends, ui.twin_time(ui.t)) == 5)
        ui.draw(screen)
        shot = ui.screenshot(screen)
        check("screenshot written", os.path.getsize(shot) > 20000)
        md = ui.save_report()
        check("C: report + csv written", "FIRST DIVERGENCE at action 6" in open(md).read() and
              os.path.exists(os.path.join(real_ui.RESULTS, "real_vs_twin.csv")))
        key(ui, pygame.K_o)
        check("O: back to the sonar-reported layout", ui.layout is None and ui.cmp.identical)
        key(ui, pygame.K_RIGHT)
        t1 = ui.t
        key(ui, pygame.K_RIGHT)
        key(ui, pygame.K_LEFT)
        check("LEFT/RIGHT step through the actions", abs(ui.t - t1) < 1e-9 and t1 in ui.r_ends)
        key(ui, pygame.K_2)
        check("noise key repredicts", ui.noise_k == 2 and ui.twin is not None)
        key(ui, pygame.K_0)
        key(ui, pygame.K_n)
        check("N: next run (the square test)", ui.run.status == "TEST" and ui.cmp.identical and
              ui.twin.commands == fake_robot.TEST_SCRIPTS["square"])
        key(ui, pygame.K_h)
        ui.draw(screen)
        key(ui, pygame.K_h)
        key(ui, pygame.K_f)
        check("F: fake run with its true layout", ui.name.startswith("FAKE") and ui.layout is not None and ui.cmp)
        for seed in range(12):                         # many fake runs incl. divergent ones, every frame region
            ui.load_fake(seed)
            for u in (0.0, 0.3, 0.7, 1.0):
                ui.t = u * ui.total()
                ui.sync = "step" if seed % 2 else "time"
                ui.draw(screen)
        check("12 fake runs render at 4 times each", True)
        check("text load (paste path)", ui.load_text(fake_robot.thonny_wrap(big_lines)) and ui.real.cols == 5)
        ui.draw(screen)
        check("no runs in pasted text is refused", not ui.load_text("hello") and ui.real.cols == 5)
        flt_ui = real_ui.RealUI()
        flt_ui.load_parser(flt, "fault")
        flt_ui.t = flt_ui.total()
        flt_ui.draw(screen)
        check("FAULT run renders", flt_ui.cmp.real_status == "FAULT HOP_TIMEOUT")
        bad_ui = real_ui.RealUI()
        bad_ui.load_text("@AGV 0 START 0,0 S 2,2\n@AGV 9 DONE NO_PATH 0,0 S\n")
        bad_ui.layout = {(2, 2)}
        bad_ui.build()
        bad_ui.draw(screen)
        check("mission with nothing to compare still renders", bad_ui.real is not None)
        live = real_ui.RealUI()
        live.go_live(iter(lines), "test")
        live.draw(screen)
        live.live.join(5)
        live.update(0.016)
        live.draw(screen)
        check("live mode mirrors the run", live.real is not None and live.run.status == "ARRIVED" and
              abs(live.t - live.real.duration) < 1e-9)
        check("ESC quits", key(ui, pygame.K_ESCAPE) is False)
    pygame.quit()
section("13 launcher and run_all_tests")
import launcher  # noqa: E402
import run_all_tests  # noqa: E402
keys = [k for k, _, _ in launcher.MENU]
check("menu has 9 entries, each gives commands for existing-style scripts", keys == list("123456789") and all(
    all(c[0].endswith(".py") and os.path.dirname(c[0]) == launcher.HERE for c in (launcher.commands_for(k) or []))
    for k in keys))
names = {os.path.basename(c[0]) for k in keys for c in (launcher.commands_for(k) or [])}
check("menu covers sim, fleet, replay, charts, tests", {"sim_ui.py", "fleet_ui.py", "real_ui.py", "experiments.py",
      "fleet_experiments.py", "run_all_tests.py", "fake_robot.py"} <= names, names)
check("unknown entry", launcher.commands_for("x") is None and launcher.main(["x", "--dry-run"]) == 2)
check("this file is found by run_all_tests", any(f.endswith("test_telemetry.py") for f in run_all_tests.find_tests())
      and run_all_tests.find_tests(["nothing_like_this"]) == [])
with tempfile.TemporaryDirectory() as d:
    good, bad1, bad2 = (os.path.join(d, n) for n in ("test_good.py", "test_bad.py", "test_trace.py"))
    open(good, "w").write("print('3/3 checks passed')\n")
    open(bad1, "w").write("import sys\nprint('1/3 checks passed')\nsys.exit(1)\n")
    open(bad2, "w").write("import os\ntry:\n    1 / 0\nexcept Exception:\n    import traceback; traceback.print_exc()\n")
    a = run_all_tests.run_one(good)
    b = run_all_tests.run_one(bad1)
    c2 = run_all_tests.run_one(bad2)
    check("passing test file", a[0] and a[2] == "3/3 checks passed", a[:3])
    check("exit code 1 = FAIL", not b[0] and "exit code 1" in b[2], b[:3])
    check("a traceback = FAIL even with exit code 0", not c2[0], c2[:3])

check("grid_nav.ROWS/COLS still 3x3 at the end", (grid_nav.ROWS, grid_nav.COLS) == (3, 3))

# ---------------------------------------------------------------------------
total = N_PASS + len(FAILS)
print()
print("%d/%d checks passed%s" % (N_PASS, total, "" if not FAILS else "  FAILED: " + ", ".join(FAILS)))
sys.exit(1 if FAILS else 0)
