# telemetry.py -- read what the REAL robot printed and turn it into something
# the simulator can play.
#
# robot_main.py prints one line per event (and saves them to run_log.txt):
#   @AGV 12345 START 0,0 S 2,2       time ms, start node, heading, goal
#   @AGV 13010 SONAR 1,0 1 19.8      node checked, 1 = blocked, median cm
#   @AGV 15720 CMD F 1,0 S           command, node and heading AFTER it
#   @AGV 31200 DONE ARRIVED 2,2 E    or NO_PATH, or FAULT <kind>
#
# Three ways in:
#   load(path)                 a run_log.txt copied from the ESP32
#   parse_text(text)           anything pasted from the Thonny shell (other
#                              lines, '>>>' prompts and prefixes are ignored)
#   LiveSource(serial_lines(port))   live over USB while the robot drives
# and one way out:
#   to_recording(run)          -> recording.Recording, so render.py / the UI
#                              can replay the real run like a simulated one.
#
# The time stamps are printed AFTER each action, so the duration of an action
# is "its time stamp minus the one before it". The test modes 'hop', 'turns',
# 'square' print CMD lines without START/DONE; those become a run with status
# TEST whose start pose is worked out backwards from the first command.
#
# Desktop only. pyserial is needed only for the live mode (pip install pyserial).

import os
import sys
import threading

from agv_config import DEFAULT
import grid_nav
from recording import Recording, Frame, heading_angle

TICKS_PERIOD = 1 << 30          # MicroPython ticks_ms() wraps here (about 12.4 days)
_HALF = TICKS_PERIOD // 2
TAG = "@AGV"
TEST = "TEST"
# used only when a duration is unknown (first command of a test-mode run)
NOMINAL_S = {'F': 2.0, 'L': 0.75, 'R': 0.75, 'U': 1.15, 'SONAR': 0.12}
_TURN_DEG = {'L': -90.0, 'R': 90.0}


def ticks_diff(b, a):
    """b - a for wrapping ESP32 tick counters (same rule as time.ticks_diff)."""
    return ((b - a + _HALF) % TICKS_PERIOD) - _HALF


def _node(s):
    a, b = s.split(",")
    return (int(a), int(b))


def _heading(s):
    if len(s) != 1 or s not in grid_nav.HEADING_NAMES:
        raise ValueError("bad heading %r" % s)
    return grid_nav.HEADING_NAMES.index(s)


def node_str(n):
    return "%d,%d" % n


class Event:
    """One telemetry line. kind = START / SONAR / CMD / DONE."""
    __slots__ = ("ms", "t", "kind", "cmd", "node", "heading", "hit", "cm",
                 "goal", "status", "line_no", "dur")

    def __init__(self, ms, kind, line_no=0):
        self.ms = ms              # raw ESP32 time stamp
        self.t = 0.0              # seconds since the run started
        self.dur = None           # seconds this action took (None = unknown)
        self.kind = kind
        self.cmd = None           # CMD: 'F','L','R','U'
        self.node = None          # START: start, SONAR: node checked, CMD/DONE: node after
        self.heading = None
        self.hit = None           # SONAR: True = blocked
        self.cm = None            # SONAR: median distance
        self.goal = None          # START
        self.status = None        # DONE
        self.line_no = line_no

    def text(self):
        if self.kind == "START":
            return "START %s %s -> %s" % (node_str(self.node), grid_nav.HEADING_NAMES[self.heading],
                                          node_str(self.goal))
        if self.kind == "SONAR":
            return "SONAR %s %s %.1f cm" % (node_str(self.node), "BLOCKED" if self.hit else "clear", self.cm)
        if self.kind == "CMD":
            return "CMD %s -> %s %s" % (self.cmd, node_str(self.node), grid_nav.HEADING_NAMES[self.heading])
        return "DONE %s %s %s" % (self.status, node_str(self.node), grid_nav.HEADING_NAMES[self.heading])


class Step:
    """One action of a run in the form compare.py uses (real and twin alike)."""
    __slots__ = ("kind", "label", "node", "heading", "hit", "cm", "t0", "t1", "known")

    def __init__(self, kind, label, node, heading, hit, cm, t0, t1, known=True):
        self.kind = kind          # 'CMD' or 'SONAR'
        self.label = label        # 'F','L','R','U' or 'SONAR'
        self.node = node          # CMD: node after; SONAR: node checked
        self.heading = heading    # heading after
        self.hit = hit
        self.cm = cm
        self.t0 = t0
        self.t1 = t1
        self.known = known        # False = duration was not measured

    @property
    def dur(self):
        return self.t1 - self.t0

    def text(self):
        if self.kind == "SONAR":
            d = "no echo" if self.cm is None or self.cm > 900 else "%.1f cm" % self.cm
            return "sonar %s %s %s" % (node_str(self.node), "BLOCKED" if self.hit else "clear", d)
        return "%s -> %s %s" % (self.label, node_str(self.node), grid_nav.HEADING_NAMES[self.heading])


class Run:
    """One mission (START .. DONE) or one test-mode command list."""

    def __init__(self, start, heading, goal, ms0, implicit=False):
        self.start = start
        self.heading = heading
        self.goal = goal
        self.ms0 = ms0
        self.implicit = implicit      # True: no START line (test mode)
        self.events = []              # SONAR / CMD events in order
        self.status = None            # 'ARRIVED', 'NO_PATH', 'FAULT <kind>', 'TEST', None = cut off
        self.end_node = start
        self.end_heading = heading
        self.warnings = []
        self.closed = False
        self._last_ms = ms0
        self._t = 0.0

    # ---- derived ---------------------------------------------------------
    @property
    def complete(self):
        return self.status is not None

    @property
    def commands(self):
        return [e.cmd for e in self.events if e.kind == "CMD"]

    @property
    def blocked(self):
        """Nodes the real sonar reported blocked, in the order found."""
        out = []
        for e in self.events:
            if e.kind == "SONAR" and e.hit and e.node not in out:
                out.append(e.node)
        return out

    @property
    def n_sonar(self):
        return sum(1 for e in self.events if e.kind == "SONAR")

    @property
    def duration(self):
        return self._t

    @property
    def fault(self):
        return self.status.split(" ", 1)[1] if self.status and self.status.startswith("FAULT") else None

    def steps(self):
        out = []
        t = 0.0
        for e in self.events:
            known = e.dur is not None
            d = e.dur if known else NOMINAL_S[e.cmd if e.kind == "CMD" else "SONAR"]
            if e.kind == "CMD":
                out.append(Step("CMD", e.cmd, e.node, e.heading, None, None, t, t + d, known))
            else:
                out.append(Step("SONAR", "SONAR", e.node, e.heading, e.hit, e.cm, t, t + d, known))
            t += d
        return out

    def grid_size(self):
        """Smallest grid (at least grid_nav's) that holds every node seen."""
        nodes = [self.start, self.goal, self.end_node] + [e.node for e in self.events]
        rows = max([grid_nav.ROWS] + [n[0] + 1 for n in nodes])
        cols = max([grid_nav.COLS] + [n[1] + 1 for n in nodes])
        return rows, cols

    def summary(self):
        s = self.status or "CUT OFF (no DONE line)"
        return "%s %s -> %s: %s, %s, %.1f s, %d sonar checks, blocked %s" % (
            node_str(self.start), grid_nav.HEADING_NAMES[self.heading], node_str(self.goal), s,
            "".join(self.commands) or "-", self.duration, self.n_sonar,
            [node_str(n) for n in self.blocked] or "none")

    def lines(self):
        """The run as @AGV lines again (round trip; used to save live runs)."""
        out = []
        if not self.implicit:
            out.append("%s %d START %s %s %s" % (TAG, self.ms0 % TICKS_PERIOD, node_str(self.start),
                                                  grid_nav.HEADING_NAMES[self.heading], node_str(self.goal)))
        for e in self.events:
            if e.kind == "CMD":
                out.append("%s %d CMD %s %s %s" % (TAG, e.ms, e.cmd, node_str(e.node),
                                                    grid_nav.HEADING_NAMES[e.heading]))
            else:
                out.append("%s %d SONAR %s %d %.1f" % (TAG, e.ms, node_str(e.node), 1 if e.hit else 0, e.cm))
        if self.status and not self.implicit:
            out.append("%s %d DONE %s %s %s" % (TAG, self._last_ms, self.status, node_str(self.end_node),
                                                 grid_nav.HEADING_NAMES[self.end_heading]))
        return out

    # ---- building (used by Parser) ----------------------------------------
    def _stamp(self, ev, first_unknown=False):
        d = ticks_diff(ev.ms, self._last_ms)
        if d < 0:
            self.warnings.append("line %d: time goes backwards by %d ms" % (ev.line_no, -d))
            d = 0
        self._last_ms = ev.ms
        if first_unknown:
            ev.dur = None
            self._t += NOMINAL_S[ev.cmd]
        else:
            ev.dur = d / 1000.0
            self._t += ev.dur
        ev.t = self._t


class Parser:
    """Feed it lines one at a time (file, paste or serial). `runs` grows."""

    def __init__(self):
        self.runs = []
        self.bad = []             # (line_no, text, reason)
        self.n_lines = 0
        self.n_events = 0
        self._cur = None
        self._node = None
        self._heading = None

    @property
    def current(self):
        """The run that is still open (robot is driving), or None."""
        return self._cur

    def feed(self, line):
        """One raw line -> Event, or None if it is not a (valid) @AGV line."""
        self.n_lines += 1
        if isinstance(line, bytes):
            line = line.decode("utf-8", "replace")
        k = line.find(TAG)
        if k < 0:
            return None
        tok = line[k + len(TAG):].split()
        try:
            ev = self._parse(tok)
        except (ValueError, IndexError) as e:
            self.bad.append((self.n_lines, line.strip(), str(e) or "malformed"))
            return None
        self.n_events += 1
        self._apply(ev)
        return ev

    def _parse(self, tok):
        ms = int(tok[0])
        kind = tok[1]
        ev = Event(ms, kind, self.n_lines)
        if kind == "START":
            ev.node, ev.heading, ev.goal = _node(tok[2]), _heading(tok[3]), _node(tok[4])
        elif kind == "SONAR":
            ev.node, ev.cm = _node(tok[2]), float(tok[4])
            if tok[3] not in ("0", "1"):
                raise ValueError("sonar flag must be 0 or 1")
            ev.hit = tok[3] == "1"
        elif kind == "CMD":
            if tok[2] not in ("F", "L", "R", "U"):
                raise ValueError("unknown command %r" % tok[2])
            ev.cmd, ev.node, ev.heading = tok[2], _node(tok[3]), _heading(tok[4])
        elif kind == "DONE":
            if len(tok) < 5:
                raise IndexError("short DONE line")
            ev.status = " ".join(tok[2:-2])
            ev.node, ev.heading = _node(tok[-2]), _heading(tok[-1])
            if ev.status not in (grid_nav.ARRIVED, grid_nav.NO_PATH) and not ev.status.startswith("FAULT"):
                raise ValueError("unknown status %r" % ev.status)
        else:
            raise ValueError("unknown event %r" % kind)
        return ev

    def _close(self):
        r = self._cur
        if r is not None:
            if r.implicit:
                r.status = TEST
                r.goal = r.end_node
            r.closed = True
        self._cur = None

    def _apply(self, ev):
        r = self._cur
        if ev.kind == "START":
            self._close()
            r = self._cur = Run(ev.node, ev.heading, ev.goal, ev.ms)
            self.runs.append(r)
            self._node, self._heading = ev.node, ev.heading
            return
        first = False
        if r is None:
            if ev.kind == "CMD":                      # test mode: no START line
                node, hd = ev.node, ev.heading        # undo the command to get the start pose
                if ev.cmd == 'F':
                    node = grid_nav.step(node, (hd + 2) % 4)
                else:
                    hd = (hd - {'R': 1, 'L': 3, 'U': 2}[ev.cmd]) % 4
                r = self._cur = Run(node, hd, ev.node, ev.ms, implicit=True)
                self.runs.append(r)
                self._node, self._heading = node, hd
                first = True
            else:
                self.bad.append((ev.line_no, ev.text(), "%s without START" % ev.kind))
                return
        if ev.kind == "CMD":
            r._stamp(ev, first)
            want = grid_nav.apply_cmd(self._node, self._heading, ev.cmd)
            if want != (ev.node, ev.heading):
                r.warnings.append("line %d: %s from %s %s should give %s %s, log says %s %s" % (
                    ev.line_no, ev.cmd, node_str(self._node), grid_nav.HEADING_NAMES[self._heading],
                    node_str(want[0]), grid_nav.HEADING_NAMES[want[1]],
                    node_str(ev.node), grid_nav.HEADING_NAMES[ev.heading]))
            self._node, self._heading = ev.node, ev.heading
            r.events.append(ev)
            r.end_node, r.end_heading = ev.node, ev.heading
            if r.implicit:
                r.goal = ev.node
        elif ev.kind == "SONAR":
            r._stamp(ev)
            ev.heading = self._heading
            ahead = grid_nav.step(self._node, self._heading)
            if ahead != ev.node:
                r.warnings.append("line %d: sonar checked %s but the node ahead is %s" % (
                    ev.line_no, node_str(ev.node), node_str(ahead)))
            r.events.append(ev)
        else:                                         # DONE
            d = ticks_diff(ev.ms, r._last_ms)
            r._last_ms = ev.ms
            r._t += max(0, d) / 1000.0
            if (ev.node, ev.heading) != (self._node, self._heading) and not ev.status.startswith("FAULT"):
                r.warnings.append("line %d: DONE at %s %s but the commands end at %s %s" % (
                    ev.line_no, node_str(ev.node), grid_nav.HEADING_NAMES[ev.heading],
                    node_str(self._node), grid_nav.HEADING_NAMES[self._heading]))
            r.status = ev.status
            r.end_node, r.end_heading = ev.node, ev.heading
            r.closed = True
            self._cur = None

    def finish(self):
        """Call at the end of a file / paste: a test-mode run gets its status."""
        if self._cur is not None and self._cur.implicit:
            self._close()
        return self.runs


# ---------------------------------------------------------------------------
def parse_lines(lines):
    p = Parser()
    for ln in lines:
        p.feed(ln)
    p.finish()
    return p


def parse_text(text):
    """Pasted Thonny output or the content of run_log.txt -> Parser (see .runs)."""
    return parse_lines(text.splitlines())


def load(path):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        return parse_lines(f)


# ---------------------------------------------------------------------------
# live: USB serial
# ---------------------------------------------------------------------------
def list_ports():
    """[(device, description)] of the serial ports, [] if pyserial is missing."""
    try:
        from serial.tools import list_ports as lp
    except ImportError:
        return []
    return [(p.device, p.description) for p in lp.comports()]


def serial_lines(port, baud=115200, stop=None, timeout=0.2):
    """Generator of text lines from a serial port ('COM5', '/dev/ttyUSB0', or a
    pyserial URL such as 'loop://'). Ends when stop() returns True."""
    try:
        import serial
    except ImportError:
        raise RuntimeError("live mode needs pyserial:  pip install pyserial")
    ser = serial.serial_for_url(port, baudrate=baud, timeout=timeout)
    try:
        for ln in reader_lines(ser, stop):
            yield ln
    finally:
        ser.close()


def reader_lines(ser, stop=None):
    """Lines from any object with read(n) (an open serial port)."""
    buf = b""
    while not (stop and stop()):
        chunk = ser.read(256)
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            ln, buf = buf.split(b"\n", 1)
            yield ln.decode("utf-8", "replace").rstrip("\r")


class LiveSource:
    """Reads lines in a background thread and keeps a Parser up to date.
    `lines` is any iterator of text lines (serial_lines(port), a test list)."""

    def __init__(self, lines, save_path=None):
        self.parser = Parser()
        self.lock = threading.Lock()
        self.error = None
        self.done = False
        self._seen = 0
        self._lines = lines
        self._save = open(save_path, "w") if save_path else None
        self._th = threading.Thread(target=self._work, daemon=True)
        self._th.start()

    def _work(self):
        try:
            for ln in self._lines:
                with self.lock:
                    ev = self.parser.feed(ln)
                if ev is not None and self._save:
                    self._save.write(ln[ln.find(TAG):].strip() + "\n")
                    self._save.flush()
        except Exception as e:                        # port unplugged etc.
            self.error = str(e)
        finally:
            self.done = True
            if self._save:
                self._save.close()

    def poll(self):
        """Number of new events since the last poll()."""
        with self.lock:
            n = self.parser.n_events - self._seen
            self._seen = self.parser.n_events
        return n

    def latest(self):
        """The newest run (may still be open), or None."""
        with self.lock:
            return self.parser.runs[-1] if self.parser.runs else None

    def join(self, timeout=None):
        self._th.join(timeout)


# ---------------------------------------------------------------------------
# Run -> Recording
# ---------------------------------------------------------------------------
class _Grid:
    """Temporarily set grid_nav.ROWS / COLS (the file itself is never edited)."""

    def __init__(self, rows, cols):
        self.size = rows, cols

    def __enter__(self):
        self.old = grid_nav.ROWS, grid_nav.COLS
        grid_nav.ROWS, grid_nav.COLS = self.size

    def __exit__(self, *a):
        grid_nav.ROWS, grid_nav.COLS = self.old


def to_recording(run, cfg=DEFAULT, rows=None, cols=None, obstacles=None):
    """Turn a real run into a Recording (mode 'real').

    Telemetry only has node-level facts, so the pose BETWEEN two lines is drawn
    as a smooth move that takes exactly the measured time; IR bits and PWM are
    unknown (None / 0). obstacles = the layout to draw; default = the nodes the
    real sonar reported blocked."""
    r0, c0 = run.grid_size()
    rows, cols = rows or r0, cols or c0
    if obstacles is None:
        obstacles = run.blocked
    s = cfg.NODE_SPACING_CM
    rec = Recording("real", rows, cols, s, obstacles, run.start, run.heading, run.goal)
    rec.dt = cfg.LOOP_MS / 1000.0
    rec.run = run
    rec.steps = steps = run.steps()
    pause = cfg.STEP_PAUSE_MS / 1000.0
    dt = rec.dt

    def xy(n):
        return n[1] * s, n[0] * s

    node, hd = run.start, run.heading
    th = heading_angle(hd)
    odo = 0.0
    learned = []
    rec.frames.append(Frame(0.0, xy(node)[0], xy(node)[1], th, None, 0, 0, 'IDLE', None, node, hd, 0.0))
    i = 1                                             # next frame index
    for st in steps:
        x0, y0 = xy(node)
        last = max(i, int(round(st.t1 / dt)))         # frame where this step ends
        n = last - i + 1
        move = max(0.05, st.dur - min(pause, 0.4 * st.dur))   # the rest is SETTLE
        for k in range(n):
            t = (i + k) * dt
            u = min(1.0, max(0.0, (t - st.t0) / move))
            x, y, a, state, sonar, o = x0, y0, th, 'SETTLE', None, odo
            if st.kind == "SONAR":
                state, sonar = 'SONAR', (st.cm, st.hit)
            elif st.label == 'F':
                x1, y1 = xy(st.node)
                x, y, o = x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, odo + s * u
                if u < 1.0:
                    state = 'FOLLOW' if u < 0.75 else 'CREEP'
            else:
                deg = _TURN_DEG.get(st.label, -180.0 if cfg.UTURN_LEFT else 180.0)
                a = th + deg * u * 3.141592653589793 / 180.0
                if u < 1.0:
                    blind = 1.0 - cfg.TURN_SEARCH_WINDOW_DEG / abs(deg)
                    state = 'TURN_BLIND' if u < blind else 'TURN_SEARCH'
            rec.frames.append(Frame(t, x, y, a, None, 0, 0, state, sonar, node, hd, o))
        i = last + 1
        if st.kind == "SONAR":
            rec.n_sonar += 1
            rec.add_event("sonar", (st.node, st.hit, st.cm))
            if st.hit:
                rec.add_event("learn", st.node)
                if st.node not in learned:
                    learned.append(st.node)
                rec.add_event("belief", frozenset(learned))
        else:
            if st.label == 'F':
                odo += s
            else:
                th += _TURN_DEG.get(st.label, -180.0 if cfg.UTURN_LEFT else 180.0) * 3.141592653589793 / 180.0
            node, hd = st.node, st.heading
            rec.frames[-1].node, rec.frames[-1].heading = node, hd
            rec.commands.append(st.label)
            rec.add_event("cmd", st.label)
    state = 'IDLE'
    if run.status is None:
        rec.outcome, rec.detail = "CUT_OFF", "log ends without a DONE line"
        state = 'FAULT'
    elif run.status == TEST:
        rec.outcome, rec.success = TEST, True
    elif run.status == grid_nav.ARRIVED:
        rec.outcome, rec.success = "ARRIVED", True
    elif run.status == grid_nav.NO_PATH:
        with _Grid(rows, cols):
            truly = grid_nav.bfs(run.start, run.goal, set(rec.obstacles)) is not None
        rec.outcome, rec.success = ("FALSE_NO_PATH", False) if truly else ("NO_PATH", True)
    else:
        rec.outcome, rec.detail = "LOST", run.fault or ""
        state = 'FAULT'
    x, y = xy(node)
    for k in range(25):
        rec.frames.append(Frame((i + k) * dt, x, y, th, None, 0, 0, state, None, node, hd, odo))
    rec.add_event("done", rec.outcome)
    rec.sim_time = run.duration
    rec.odo = odo
    rec.belief = set(learned)
    rec.final_xy = (x, y)
    return rec


# ---------------------------------------------------------------------------
def describe(parser, out=None):
    w = (out or sys.stdout).write
    w("%d lines, %d @AGV events, %d run(s), %d bad line(s)\n" % (
        parser.n_lines, parser.n_events, len(parser.runs), len(parser.bad)))
    for k, r in enumerate(parser.runs):
        w("run %d: %s\n" % (k + 1, r.summary()))
        for st in r.steps():
            w("   %7.2f s  %-28s %s\n" % (st.t1, st.text(),
                                         ("%.2f s" % st.dur) if st.known else "(time unknown)"))
        for msg in r.warnings:
            w("   WARNING %s\n" % msg)
    for no, txt, why in parser.bad:
        w("bad line %d (%s): %s\n" % (no, why, txt))


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Read AGV telemetry (@AGV lines).")
    ap.add_argument("log", nargs="?", help="run_log.txt (or any text file with @AGV lines)")
    ap.add_argument("--paste", action="store_true", help="read pasted Thonny output from the keyboard "
                    "(finish with Ctrl+Z Enter on Windows, Ctrl+D elsewhere)")
    ap.add_argument("--port", help="live: serial port, e.g. COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--save", help="live / paste: also save the @AGV lines to this file")
    ap.add_argument("--list-ports", action="store_true")
    a = ap.parse_args(argv)
    if a.list_ports:
        ports = list_ports()
        for dev, desc in ports:
            print(dev, "-", desc)
        if not ports:
            print("no serial ports found (or pyserial is not installed)")
        return 0
    if a.port:
        print("listening on %s (Ctrl+C to stop) ..." % a.port)
        p = Parser()
        out = open(a.save, "w") if a.save else None
        try:
            for ln in serial_lines(a.port, a.baud):
                ev = p.feed(ln)
                if ev is not None:
                    print("%8.2f s  %s" % (ev.t, ev.text()))
                    if out:
                        out.write(ln[ln.find(TAG):].strip() + "\n")
                        out.flush()
        except KeyboardInterrupt:
            pass
        finally:
            if out:
                out.close()
        p.finish()
    elif a.paste:
        print("paste the Thonny output, then end the input:")
        text = sys.stdin.read()
        p = parse_text(text)
        if a.save:
            with open(a.save, "w") as f:
                for r in p.runs:
                    f.write("\n".join(r.lines()) + "\n")
    else:
        path = a.log or "run_log.txt"
        if not os.path.exists(path):
            print("file not found:", path)
            return 2
        p = load(path)
    describe(p)
    return 0


if __name__ == "__main__":
    sys.exit(main())
