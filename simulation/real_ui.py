# real_ui.py -- "real vs predicted": replay a REAL run of the robot next to the
# digital twin's prediction for the same start, goal and obstacle layout.
#
#   python simulation/real_ui.py run_log.txt          # a log copied from the ESP32
#   python simulation/real_ui.py                      # run_log.txt if it exists, else a FAKE robot
#   python simulation/real_ui.py --fake 7             # fake robot (twin + noise), seed 7
#   python simulation/real_ui.py run_log.txt --layout 1,1 2,1     # the layout you really built
#   python simulation/real_ui.py --port COM5          # LIVE: mirror the robot while it drives
#   python simulation/real_ui.py run_log.txt --shot out.png --at div     # one screenshot
#
# Left = the real robot (from the '@AGV' telemetry lines; the pose between two
# lines is drawn as a smooth move that takes exactly the measured time).
# Right = the twin flying the same mission. The table lists every action with
# its real and predicted duration; the first action where the command or the
# sonar answer differs is the FIRST DIVERGENCE (red).
#
# Keys: SPACE play/pause, R restart, LEFT/RIGHT previous/next action, UP/DOWN
# speed, TAB sync by time / by action, D jump to the divergence, click a node =
# edit the twin's layout, O = layout back to "what the sonar reported", 0-3 twin
# noise, S twin seed, F new fake run, N next run in the file, Ctrl+V paste
# Thonny output, drop a file on the window, C save report (md + csv),
# P screenshot, H help, ESC quit.

import bisect
import os
import sys

import pygame

from agv_config import DEFAULT
import grid_nav
import compare
import fake_robot
import render
from render import BG, PANEL, PANEL_HI, INK, MUTED, BLUE, ORANGE, GREEN, RED, PURPLE, GOLD, TEAL, text
import telemetry

W, H = 1440, 820
HERE = os.path.dirname(os.path.abspath(__file__))
CAPTURES = os.path.join(HERE, "captures")
RESULTS = os.path.join(HERE, "results")
SPEEDS = (0.25, 0.5, 1.0, 2.0, 4.0, 8.0)
ARENA_L = pygame.Rect(16, 104, 440, 440)
ARENA_R = pygame.Rect(468, 104, 440, 440)
TABLE = pygame.Rect(924, 80, 500, 572)
BAR_X0, BAR_X1 = 96, W - 16
BAR_REAL = pygame.Rect(BAR_X0, 676, BAR_X1 - BAR_X0, 26)
BAR_TWIN = pygame.Rect(BAR_X0, 718, BAR_X1 - BAR_X0, 26)
ROW_H = 19
STEP_COLOR = {'F': BLUE, 'L': ORANGE, 'R': ORANGE, 'U': GOLD, 'SONAR': PURPLE}


def short(st):
    if st is None:
        return "-"
    if st.kind == "SONAR":
        if st.hit:
            return "sonar %s BLOCKED %.0f" % (telemetry.node_str(st.node), st.cm)
        return "sonar %s clear" % telemetry.node_str(st.node)
    return "%s -> %s %s" % (st.label, telemetry.node_str(st.node), grid_nav.HEADING_NAMES[st.heading])


def fit(s, size, width, **kw):
    """Cut a string with '...' so it fits `width` pixels."""
    f = render.font(size, kw.get("bold", False), kw.get("mono", False))
    if f.size(s)[0] <= width:
        return s
    while s and f.size(s + "...")[0] > width:
        s = s[:-1]
    return s + "..."


class RealUI:
    def __init__(self, cfg=DEFAULT):
        self.cfg = cfg
        self.parser = None
        self.name = ""
        self.run_i = 0
        self.layout = None            # None = what the real sonar reported
        self.noise_k = 0
        self.seed = 0
        self.fake_seed = 0
        self.t = 0.0
        self.playing = True
        self.speed_i = 2
        self.sync = "time"
        self.help = False
        self.msg = ""
        self.msg_t = 0.0
        self.live = None
        self.live_name = ""
        self.error = ""
        self.real = self.twin = self.cmp = None
        self.drag = False
        self.hover = None

    # ------------------------------------------------------------ loading
    def load_parser(self, parser, name, layout=None, run_i=None):
        if not parser.runs:
            self.say("no '@AGV' runs found in " + name)
            return False
        self.parser, self.name, self.layout = parser, name, layout
        self.run_i = len(parser.runs) - 1 if run_i is None else max(0, min(run_i, len(parser.runs) - 1))
        self.t = 0.0
        self.playing = True
        self.build()
        return True

    def load_file(self, path, layout=None, run_i=None):
        try:
            p = telemetry.load(path)
        except OSError as e:
            self.say("cannot read %s: %s" % (path, e))
            return False
        return self.load_parser(p, os.path.basename(path), layout, run_i)

    def load_text(self, txt, name="pasted text"):
        return self.load_parser(telemetry.parse_text(txt), name)

    def load_fake(self, seed=None):
        if seed is not None:
            self.fake_seed = seed
        obs = fake_robot.random_layout(self.fake_seed)
        lines, _ = fake_robot.fake_run(obs, noise_k=1, seed=self.fake_seed)
        ok = self.load_parser(telemetry.parse_lines(lines),
                              "FAKE robot (twin + noise level 1, seed %d)" % self.fake_seed, layout=set(obs))
        self.fake_seed += 1
        return ok

    def go_live(self, lines, name, save_path=None):
        self.live = telemetry.LiveSource(lines, save_path)
        self.live_name = name
        self.name = "LIVE " + name
        self.parser = self.live.parser

    @property
    def run(self):
        return self.parser.runs[self.run_i]

    def build(self):
        """(Re)compute the twin prediction and the comparison for the current run."""
        self.error = ""
        try:
            self.real, self.twin, self.cmp = compare.compare_run(
                self.run, self.layout, self.noise_k, self.seed, self.cfg)
        except ValueError as e:
            self.error = "twin cannot fly this mission: %s" % e
            self.real = telemetry.to_recording(self.run, self.cfg, obstacles=self.layout)
            self.twin = self.cmp = None
        r = self.real
        self.view_l = render.ArenaView(ARENA_L, self.cfg, r.rows, r.cols)
        self.view_r = render.ArenaView(ARENA_R, self.cfg, r.rows, r.cols)
        self.rs = compare.steps_of(self.real)
        self.ts = compare.steps_of(self.twin) if self.twin else []
        self.r_ends = [s.t1 for s in self.rs]
        self.t_ends = [s.t1 for s in self.ts]
        self.t = min(self.t, self.total())

    # ------------------------------------------------------------ time mapping
    def twin_time(self, tr):
        """Twin clock for the real clock tr (identity when synced by time)."""
        if self.twin is None:
            return 0.0
        if self.sync == "time" or not self.rs or not self.ts:
            return min(tr, self.twin.duration)
        k = bisect.bisect_right(self.r_ends, tr)
        if k < len(self.rs):
            if k >= len(self.ts):
                return self.twin.duration
            s, q = self.rs[k], self.ts[k]
            return q.t0 + (tr - s.t0) / max(1e-6, s.dur) * q.dur
        n = min(len(self.rs), len(self.ts))
        if len(self.rs) > len(self.ts):
            return self.twin.duration
        return min(self.twin.duration, self.ts[n - 1].t1 + (tr - self.r_ends[-1]))

    def total(self):
        """Length of the shared clock so that BOTH replays reach their end."""
        t = self.real.duration
        if self.twin is None:
            return t
        if self.sync == "time" or not self.rs or not self.ts:
            return max(t, self.twin.duration)
        end = self.r_ends[-1]
        at_end = self.ts[min(len(self.rs), len(self.ts)) - 1].t1 if len(self.rs) <= len(self.ts) \
            else self.twin.duration
        return max(t, end + max(0.0, self.twin.duration - at_end))

    @staticmethod
    def frame(rec, t):
        return max(0, min(len(rec.frames) - 1, int(round(t / rec.dt))))

    def step_at(self, ends, t):
        return min(bisect.bisect_right(ends, t), len(ends) - 1) if ends else -1

    def jump_step(self, d):
        if not self.rs:
            return
        k = bisect.bisect_right(self.r_ends, self.t + 1e-6)
        if d > 0:
            self.t = self.r_ends[min(k, len(self.rs) - 1)] if k < len(self.rs) else self.total()
        else:
            k = bisect.bisect_left(self.r_ends, self.t - 1e-6) - 1
            self.t = self.r_ends[k] if k >= 0 else 0.0
        self.playing = False

    def jump_divergence(self):
        c = self.cmp
        if c is None or c.diverged_at is None:
            self.say("no divergence in this run")
            return
        k = c.diverged_at
        self.t = self.rs[k].t0 + 0.02 if k < len(self.rs) else (self.r_ends[-1] if self.rs else 0.0)
        self.playing = False

    # ------------------------------------------------------------ input
    def say(self, s):
        self.msg, self.msg_t = s, 4.0

    def toggle_node(self, node):
        if node is None or node == self.run.start:
            return
        if self.layout is None:
            self.layout = set(self.run.blocked)
        self.layout ^= {node}
        self.build()
        self.say("twin layout edited: %s" % (", ".join(telemetry.node_str(n) for n in sorted(self.layout)) or "empty"))

    def save_report(self):
        if self.cmp is None:
            return None
        os.makedirs(RESULTS, exist_ok=True)
        md = os.path.join(RESULTS, "real_vs_twin.md")
        with open(md, "w") as f:
            f.write(compare.report_md(self.cmp, "Real run vs twin prediction (%s, run %d)" % (
                self.name, self.run_i + 1)))
        compare.write_csv(self.cmp, os.path.join(RESULTS, "real_vs_twin.csv"))
        self.say("saved simulation/results/real_vs_twin.md and .csv")
        return md

    def screenshot(self, surf, path=None):
        if path is None:
            os.makedirs(CAPTURES, exist_ok=True)
            k = 1
            while os.path.exists(os.path.join(CAPTURES, "real_%03d.png" % k)):
                k += 1
            path = os.path.join(CAPTURES, "real_%03d.png" % k)
        pygame.image.save(surf, path)
        self.say("saved " + os.path.relpath(path))
        return path

    def paste(self):
        txt = None
        try:
            txt = pygame.scrap.get_text()
        except Exception:
            try:
                import tkinter
                r = tkinter.Tk()
                r.withdraw()
                txt = r.clipboard_get()
                r.destroy()
            except Exception:
                txt = None
        if not txt or telemetry.TAG not in txt:
            self.say("clipboard has no '@AGV' lines")
            return False
        return self.load_text(txt, "pasted Thonny output")

    def handle(self, ev, surf=None):
        """One pygame event. Returns False to quit."""
        if ev.type == pygame.QUIT:
            return False
        if ev.type == pygame.DROPFILE:
            self.load_file(ev.file)
        elif ev.type == pygame.KEYDOWN:
            k = ev.key
            if k == pygame.K_ESCAPE:
                return False
            if k == pygame.K_v and (ev.mod & (pygame.KMOD_CTRL | pygame.KMOD_META)):
                self.paste()
            elif k == pygame.K_SPACE:
                if self.t >= self.total() - 1e-6:
                    self.t = 0.0
                    self.playing = True
                else:
                    self.playing = not self.playing
            elif k == pygame.K_r:
                self.t, self.playing = 0.0, True
            elif k == pygame.K_RIGHT:
                self.jump_step(1)
            elif k == pygame.K_LEFT:
                self.jump_step(-1)
            elif k == pygame.K_UP:
                self.speed_i = min(len(SPEEDS) - 1, self.speed_i + 1)
            elif k == pygame.K_DOWN:
                self.speed_i = max(0, self.speed_i - 1)
            elif k == pygame.K_TAB:
                self.sync = "step" if self.sync == "time" else "time"
                self.t = min(self.t, self.total())
                self.say("sync by " + ("ACTION (both robots do action n together)" if self.sync == "step"
                                       else "TIME (same clock)"))
            elif k == pygame.K_d:
                self.jump_divergence()
            elif k == pygame.K_o:
                self.layout = None
                self.build()
                self.say("twin layout = nodes the real sonar reported blocked")
            elif pygame.K_0 <= k <= pygame.K_3:
                self.noise_k = k - pygame.K_0
                self.build()
                self.say("twin noise level %d%s" % (self.noise_k, "" if self.noise_k else " (ideal robot)"))
            elif k == pygame.K_s:
                self.seed += 1
                self.build()
                self.say("twin seed %d" % self.seed)
            elif k == pygame.K_f:
                self.live = None
                self.load_fake()
            elif k == pygame.K_n and self.parser and len(self.parser.runs) > 1:
                self.run_i = (self.run_i + 1) % len(self.parser.runs)
                self.layout, self.t, self.playing = None, 0.0, True
                self.build()
            elif k == pygame.K_c:
                self.save_report()
            elif k == pygame.K_p and surf is not None:
                self.screenshot(surf)
            elif k == pygame.K_h or k == pygame.K_F1:
                self.help = not self.help
        elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
            if BAR_REAL.inflate(0, 12).collidepoint(ev.pos) or BAR_TWIN.inflate(0, 12).collidepoint(ev.pos):
                self.drag = True
                self.scrub(ev.pos[0])
            elif self.real is not None:
                for view in (self.view_l, self.view_r):
                    if view.rect.collidepoint(ev.pos):
                        self.toggle_node(view.node_at(ev.pos))
        elif ev.type == pygame.MOUSEBUTTONUP and ev.button == 1:
            self.drag = False
        elif ev.type == pygame.MOUSEMOTION:
            if self.drag:
                self.scrub(ev.pos[0])
            self.hover = None
            if self.real is not None:
                for view in (self.view_l, self.view_r):
                    if view.rect.collidepoint(ev.pos):
                        self.hover = (view, view.node_at(ev.pos))
        return True

    def scrub(self, x):
        u = (x - BAR_X0) / float(BAR_X1 - BAR_X0)
        self.t = max(0.0, min(1.0, u)) * self.total()
        self.playing = False

    # ------------------------------------------------------------ update
    def update(self, dt):
        self.msg_t = max(0.0, self.msg_t - dt)
        if self.live is not None:
            if self.live.poll() and self.live.latest() is not None:
                self.run_i = len(self.parser.runs) - 1
                with self.live.lock:
                    self.build()
                self.t = self.real.duration            # follow the robot
                self.playing = False
            if self.live.error and not self.msg_t:
                self.say("serial: " + self.live.error)
        if self.real is None:
            return
        if self.playing:
            self.t += dt * SPEEDS[self.speed_i]
            if self.t >= self.total():
                self.t = self.total()
                self.playing = False

    # ------------------------------------------------------------ drawing
    def draw(self, surf):
        surf.fill(BG)
        text(surf, "AGV  real robot vs digital twin", (16, 10), 20, INK, bold=True)
        src = self.name or "no log"
        if self.parser and len(self.parser.runs) > 1:
            src += "   run %d / %d (N = next)" % (self.run_i + 1, len(self.parser.runs))
        text(surf, fit(src, 14, 620), (360, 14), 14, MUTED)
        text(surf, "H = help", (W - 16, 14), 14, MUTED, anchor="tr")
        if self.live is not None:
            col = RED if not self.live.done else MUTED
            pygame.draw.rect(surf, col, (W - 190, 8, 96, 24), border_radius=6)
            text(surf, "LIVE" if not self.live.done else "LIVE ended", (W - 142, 20), 13, (15, 18, 24), bold=True, anchor="c")
        if self.real is None:
            msg = "waiting for the first '@AGV' line from the robot ..." if self.live else \
                "no run loaded: drop a run_log.txt on the window, Ctrl+V to paste, F = fake robot"
            text(surf, msg, (W // 2, H // 2), 20, MUTED, anchor="c")
            self._footer(surf)
            return
        self._verdict(surf)
        fr = self.frame(self.real, self.t)
        tt = self.twin_time(self.t)
        with telemetry._Grid(self.real.rows, self.real.cols):
            hv = self.hover[1] if self.hover and self.hover[0] is self.view_l else None
            self.view_l.draw(surf, self.real, fr, hover=hv)
            if self.twin is not None:
                ft = self.frame(self.twin, tt)
                hv = self.hover[1] if self.hover and self.hover[0] is self.view_r else None
                self.view_r.draw(surf, self.twin, ft, hover=hv)
            else:
                pygame.draw.rect(surf, PANEL, ARENA_R, border_radius=10)
                text(surf, fit(self.error, 14, ARENA_R.w - 30), ARENA_R.center, 14, RED, anchor="c")
        for rect, col, lab in ((ARENA_L, GREEN, "REAL ROBOT   (telemetry)"),
                               (ARENA_R, BLUE, "TWIN PREDICTION")):
            pygame.draw.rect(surf, col, rect, 2, border_radius=10)
            text(surf, lab, (rect.x + 4, rect.y - 21), 14, col, bold=True)
        lay = "layout: sonar-reported" if self.layout is None else "layout: entered (O = reset)"
        text(surf, "%s, noise %d" % (lay, self.noise_k), (ARENA_R.right - 4, ARENA_R.y - 20), 12, MUTED, anchor="tr")
        self._card(surf, pygame.Rect(ARENA_L.x, 552, ARENA_L.w, 100), self.real, fr, self.t, self.rs,
                   self.r_ends, self.cmp.real_status if self.cmp else (self.run.status or "CUT_OFF"), GREEN)
        if self.twin is not None:
            self._card(surf, pygame.Rect(ARENA_R.x, 552, ARENA_R.w, 100), self.twin, self.frame(self.twin, tt),
                       tt, self.ts, self.t_ends, self.cmp.twin_status, BLUE)
        self._table(surf, tt)
        self._timeline(surf, tt)
        self._footer(surf)
        if self.help:
            self._help(surf)

    def _verdict(self, surf):
        c = self.cmp
        r = pygame.Rect(16, 44, W - 32, 28)
        if c is None:
            col, s = RED, self.error
        elif c.identical:
            col, s = GREEN, c.verdict()
        else:
            col, s = RED, c.verdict() + "    (D = jump there)"
        pygame.draw.rect(surf, col, r, border_radius=7)
        text(surf, fit(s, 15, r.w - 24, bold=True), (r.x + 12, r.centery), 15, (15, 18, 24), bold=True, anchor="ml")

    def _card(self, surf, r, rec, fi, t, steps, ends, status, col):
        pygame.draw.rect(surf, PANEL, r, border_radius=10)
        f = rec.frames[fi]
        k = self.step_at(ends, t)
        doing = "finished" if (not steps or t >= ends[-1]) else short(steps[k])
        st = rec.stats_at(fi)
        ok = rec.success
        pygame.draw.rect(surf, GREEN if ok else RED, (r.x + 12, r.y + 10, 10, 10), border_radius=3)
        text(surf, "%s%s" % (status, ("  (%s)" % rec.outcome) if rec.outcome not in (status, "LOST") else ""),
             (r.x + 30, r.y + 6), 15, INK, bold=True)
        text(surf, "%.2f / %.2f s" % (min(t, rec.duration), getattr(rec, "sim_time", rec.duration)),
             (r.right - 12, r.y + 6), 15, col, bold=True, mono=True, anchor="tr")
        text(surf, "now: " + doing, (r.x + 12, r.y + 31), 14, INK, mono=True)
        node = "%s %s" % (telemetry.node_str(f.node), grid_nav.HEADING_NAMES[f.heading]) if f.node else "?"
        text(surf, "node %s   moves %d   turns %d   sonar %d   boxes found %d" % (
            node, st["moves"], st["turns"], st["sonar"], st["learned"]), (r.x + 12, r.y + 53), 13, MUTED)
        text(surf, fit("commands: " + ("".join(st["cmds"]) or "-"), 13, r.w - 24, mono=True),
             (r.x + 12, r.y + 74), 13, MUTED, mono=True)

    def _table(self, surf, tt):
        r = TABLE
        pygame.draw.rect(surf, PANEL, r, border_radius=10)
        cols = (r.x + 10, r.x + 40, r.x + 202, r.x + 372, r.x + 418, r.x + 464)
        heads = ("#", "REAL", "TWIN", "real s", "twin s", "diff")
        for x, h in zip(cols, heads):
            text(surf, h, (x, r.y + 8), 12, MUTED, bold=True)
        c = self.cmp
        if c is None:
            return
        foot = 132
        n_vis = (r.h - 30 - foot) // ROW_H
        cur = self.step_at(self.r_ends, self.t)
        if self.rs and self.t >= self.r_ends[-1]:
            cur = max(cur, self.step_at(self.t_ends, tt))
        first = max(0, min(len(c.rows) - n_vis, cur - n_vis // 2))
        y = r.y + 28
        for row in c.rows[first:first + n_vis]:
            div = c.diverged_at == row.i
            after = c.diverged_at is not None and row.i > c.diverged_at
            if div:
                pygame.draw.rect(surf, (120, 36, 36), (r.x + 4, y - 1, r.w - 8, ROW_H), border_radius=4)
            elif row.i == cur:
                pygame.draw.rect(surf, PANEL_HI, (r.x + 4, y - 1, r.w - 8, ROW_H), border_radius=4)
            ink = MUTED if after else INK
            text(surf, "%d" % (row.i + 1), (cols[0], y), 12, MUTED, mono=True)
            text(surf, fit(short(row.real), 12, 158, mono=True), (cols[1], y), 12, ink, mono=True)
            text(surf, fit(short(row.twin), 12, 166, mono=True), (cols[2], y), 12,
                 RED if (div or after) and not row.same else ink, mono=True)
            if row.real is not None:
                text(surf, "%.2f" % row.real.dur if row.real.known else "?", (cols[3], y), 12, ink, mono=True)
            if row.twin is not None:
                text(surf, "%.2f" % row.twin.dur, (cols[4], y), 12, ink, mono=True)
            if row.delta is not None and not after and not div:
                text(surf, "%+.2f" % row.delta, (cols[5], y), 12,
                     ORANGE if row.flag else MUTED, mono=True, bold=bool(row.flag))
            y += ROW_H
        # summary: timing per action type over the matched part
        y = r.bottom - foot + 6
        pygame.draw.line(surf, PANEL_HI, (r.x + 10, y - 4), (r.right - 10, y - 4), 1)
        text(surf, "timing over the %d matched actions (real / twin)" % len(c.matched), (r.x + 10, y), 12, MUTED, bold=True)
        if len(c.rows) > n_vis:
            text(surf, "rows %d-%d of %d" % (first + 1, min(len(c.rows), first + n_vis), len(c.rows)),
                 (r.right - 10, y), 11, MUTED, anchor="tr")
        y += 19
        x = r.x + 10
        for k in compare.KINDS + ("ALL",):
            if k not in c.stats:
                continue
            n, a, b, q = c.stats[k]
            col = ORANGE if abs(q - 1) > 0.15 else INK
            text(surf, "total" if k == "ALL" else k.lower() if k == "SONAR" else k, (x, y), 12, MUTED, bold=True)
            text(surf, "x%.2f" % q, (x, y + 16), 14, col, bold=True, mono=True)
            text(surf, "%.2f/%.2f" % (a, b), (x, y + 35), 11, MUTED, mono=True)
            text(surf, "n=%d" % n, (x, y + 49), 11, MUTED, mono=True)
            x += 80
        hints = c.hints()
        warn = len(self.run.warnings) + (len(self.parser.bad) if self.parser else 0)
        line = hints[0] if hints else ("log warnings: %d (see telemetry.py <file>)" % warn if warn else
                                       "orange = differs by more than 0.15 s and 20 %")
        text(surf, fit(line, 12, r.w - 20), (r.x + 10, r.bottom - 22), 12, ORANGE if hints or warn else MUTED)

    def _timeline(self, surf, tt):
        total = max(1e-6, self.total())
        scale = (BAR_X1 - BAR_X0) / total
        c = self.cmp
        for bar, steps, rec, t, lab, col in ((BAR_REAL, self.rs, self.real, self.t, "REAL", GREEN),
                                             (BAR_TWIN, self.ts, self.twin, tt, "TWIN", BLUE)):
            text(surf, lab, (16, bar.centery), 14, col, bold=True, anchor="ml")
            pygame.draw.rect(surf, PANEL, bar, border_radius=5)
            if rec is None:
                continue
            for k, s in enumerate(steps):
                x0 = BAR_X0 + s.t0 * scale
                w = max(1.0, s.dur * scale - 1)
                sc = RED if (s.kind == "SONAR" and s.hit) else STEP_COLOR[s.label]
                if c is not None and c.diverged_at is not None and k >= c.diverged_at:
                    sc = tuple(int(v * 0.45 + 20) for v in sc)
                pygame.draw.rect(surf, sc, (x0, bar.y + 3, w, bar.h - 6), border_radius=2)
                if w > 13 and s.kind == "CMD":
                    text(surf, s.label, (x0 + w / 2, bar.centery), 11, (15, 18, 24), bold=True, anchor="c")
            if c is not None and c.diverged_at is not None:
                k = c.diverged_at
                td = steps[k].t0 if k < len(steps) else (steps[-1].t1 if steps else 0.0)
                x = BAR_X0 + td * scale
                pygame.draw.line(surf, RED, (x, bar.y - 5), (x, bar.bottom + 5), 3)
                render.poly(surf, RED, [(x - 6, bar.y - 9), (x + 6, bar.y - 9), (x, bar.y - 1)])
            x = BAR_X0 + min(t, total) * scale
            pygame.draw.line(surf, (255, 255, 255), (x, bar.y - 3), (x, bar.bottom + 3), 2)
        text(surf, "%.1f s" % total, (BAR_X1, BAR_TWIN.bottom + 6), 11, MUTED, anchor="tr")
        text(surf, "0", (BAR_X0, BAR_TWIN.bottom + 6), 11, MUTED)
        x = BAR_X0 + 40
        for lab, col in (("F hop", BLUE), ("turn", ORANGE), ("U-turn", GOLD), ("sonar clear", PURPLE),
                         ("sonar BLOCKED", RED)):
            pygame.draw.rect(surf, col, (x, BAR_TWIN.bottom + 8, 10, 10), border_radius=2)
            x = text(surf, lab, (x + 15, BAR_TWIN.bottom + 6), 11, MUTED).right + 18

    def _footer(self, surf):
        s = "%s   speed x%g   sync: %s (TAB)" % ("PLAY" if self.playing else "PAUSE", SPEEDS[self.speed_i],
                                               "time" if self.sync == "time" else "action")
        text(surf, s, (16, H - 24), 13, INK, bold=True)
        if self.msg_t > 0:
            text(surf, fit(self.msg, 13, 760), (W - 16, H - 24), 13, GOLD, anchor="tr")
        else:
            text(surf, "SPACE play  LEFT/RIGHT action  D divergence  click node = edit twin layout  F fake run  C report  P shot",
                 (W - 16, H - 24), 12, MUTED, anchor="tr")

    def _help(self, surf):
        lines = [
            "SPACE  play / pause            R  restart",
            "LEFT / RIGHT  previous / next action       UP / DOWN  speed",
            "TAB  sync by TIME (same clock) or by ACTION (action n side by side)",
            "D  jump to the first divergence",
            "click a node  add / remove a box in the TWIN's layout (the prediction is redone)",
            "O  layout back to 'the nodes the real sonar reported blocked'",
            "0-3  twin noise level (0 = ideal robot)      S  next twin seed",
            "F  new FAKE robot run (twin + noise)         N  next run in the file",
            "Ctrl+V  paste Thonny output      drop a file on the window to load it",
            "C  save simulation/results/real_vs_twin.md + .csv      P  screenshot",
            "",
            "Divergence = first action where the command or the sonar answer differs.",
            "Timing columns compare only the actions before it.",
            "The real robot's pose between two telemetry lines is interpolated.",
        ]
        box = pygame.Rect(0, 0, 760, 60 + 24 * len(lines))
        box.center = (W // 2, H // 2)
        shade = pygame.Surface((W, H), pygame.SRCALPHA)
        shade.fill((0, 0, 0, 150))
        surf.blit(shade, (0, 0))
        pygame.draw.rect(surf, PANEL, box, border_radius=12)
        pygame.draw.rect(surf, PANEL_HI, box, 2, border_radius=12)
        text(surf, "real_ui.py  keys", (box.x + 24, box.y + 16), 18, INK, bold=True)
        for i, ln in enumerate(lines):
            text(surf, ln, (box.x + 24, box.y + 52 + 24 * i), 14, INK if ln and ln[0] != "D" or i < 10 else MUTED)


# ---------------------------------------------------------------------------
def make_ui(a):
    ui = RealUI()
    layout = compare.parse_layout(a.layout) if a.layout is not None else None
    if a.port:
        ui.go_live(telemetry.serial_lines(a.port, a.baud), a.port, a.save)
    elif a.fake is not None:
        ui.load_fake(a.fake)
    else:
        path = a.log
        if path is None:
            for cand in ("run_log.txt", os.path.join(HERE, "run_log.txt")):
                if os.path.exists(cand):
                    path = cand
                    break
        if path is None or not ui.load_file(path, layout, a.run - 1 if a.run else None):
            if path is not None:
                print("could not load", path, "- showing a fake run instead")
            ui.load_fake(0)
            ui.say("no run_log.txt: this is a FAKE robot (twin + noise). Drop a log on the window.")
    return ui


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Replay a real AGV run next to the twin's prediction.")
    ap.add_argument("log", nargs="?", help="run_log.txt")
    ap.add_argument("--run", type=int, default=0, help="which run in the file (1 = first, default last)")
    ap.add_argument("--layout", nargs="*", help="true obstacle nodes for the twin, e.g. 1,1 2,1")
    ap.add_argument("--fake", type=int, nargs="?", const=0, default=None, help="fake robot with this seed")
    ap.add_argument("--port", help="live serial port, e.g. COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--save", help="live: also save the @AGV lines to this file")
    ap.add_argument("--shot", help="save one screenshot and quit")
    ap.add_argument("--at", default="0.6", help="--shot: 0..1 of the run, 'div' or 'end'")
    ap.add_argument("--sync", choices=("time", "step"), default="time")
    a = ap.parse_args(argv)
    pygame.init()
    try:
        pygame.scrap.init()
    except Exception:
        pass
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("AGV real vs predicted")
    ui = make_ui(a)
    ui.sync = a.sync
    if a.shot:
        if ui.real is not None:
            if a.at == "div":
                ui.jump_divergence()
                ui.t += 0.05
            elif a.at == "end":
                ui.t = ui.total()
            else:
                ui.t = float(a.at) * ui.total()
            ui.playing = False
        ui.draw(screen)
        pygame.image.save(screen, a.shot)
        print("saved", a.shot)
        if ui.cmp:
            print(ui.cmp.verdict())
        pygame.quit()
        return 0
    clock = pygame.time.Clock()
    go = True
    while go:
        dt = clock.tick(60) / 1000.0
        for ev in pygame.event.get():
            go = ui.handle(ev, screen) and go
        ui.update(dt)
        ui.draw(screen)
        pygame.display.flip()
    pygame.quit()
    return 0


if __name__ == "__main__":
    sys.exit(main())
