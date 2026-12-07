# sim_ui.py -- pygame front end for the AGV simulators.
#
#   python sim_ui.py                         interactive window
#   python sim_ui.py --demo demo.mp4         scripted demo, recorded (works headless)
#   python sim_ui.py --shot shot.png         one screenshot (works headless)
#
# GRID mode = abstract sim_core.World (fast).  TWIN mode = continuous digital
# twin (twin.py + node_layer.py). Both are driven by the unchanged
# grid_nav.navigate(). A mission is simulated in one go (a few ms) and then
# played back, which is what makes pause / step / scrub / replay exact.

import argparse
import math
import os
import random
import sys
import time

import pygame

import glob

from agv_config import DEFAULT, noise_level
import grid_nav
from node_layer import is_junction
import missions
import recording
import render
from render import (ArenaView, text, BG, PANEL, PANEL_HI, INK, MUTED, BLUE, ORANGE,
                    GREEN, RED, PURPLE, GOLD, STATE_COLOR)
import sim_core

HERE = os.path.dirname(os.path.abspath(__file__))
CAPTURES = os.path.join(HERE, "captures")
SPEEDS = (0.25, 0.5, 1, 2, 4, 8, 16)
LEVELS = (0, 0.5, 1, 2, 3, 4, 6)
W, H = 1360, 848
TOP, PANEL_W, TL_H = 46, 404, 92
CMD_COLOR = {'F': BLUE, 'L': ORANGE, 'R': ORANGE, 'U': PURPLE}
OUT_COLOR = {"ARRIVED": GREEN, "NO_PATH": GOLD, "RUNNING": BLUE, "READY": MUTED}
HELP = [
    ("SPACE", "run / pause"), ("R", "restart"), ("← →", "previous / next command"),
    (", .", "one frame back / forward"), ("↑ ↓", "playback speed"), ("M", "grid / twin mode"),
    ("K", "next planner"), ("J", "next belief model"), ("D", "dynamic obstacles on / off"),
    ("X", "expanded nodes + g values"), ("TAB", "results viewer (charts)"),
    ("T  B", "TRUE / BELIEF overlay"), ("N  C", "random layout / clear"),
    ("0-6", "noise level"), ("S", "new noise seed"), ("[ ]  - =", "columns / rows"),
    ("Q E", "rotate start heading"), ("P", "screenshot"), ("V  G", "record MP4 / GIF"),
    ("click", "toggle obstacle"), ("right-click", "set goal"), ("shift-click", "set start"),
    ("drag timeline", "scrub"), ("H", "hide this help"),
]


class Capture:
    """Screenshot + MP4/GIF recording of the window."""

    def __init__(self):
        self.writer = None
        self.kind = None
        self.path = None
        self.gif = []
        self.n = 0

    @staticmethod
    def _arr(surf):
        return pygame.surfarray.array3d(surf).swapaxes(0, 1)

    def shot(self, surf, path=None):
        os.makedirs(CAPTURES, exist_ok=True)
        path = path or os.path.join(CAPTURES, time.strftime("shot_%Y%m%d_%H%M%S.png"))
        pygame.image.save(surf, path)
        return path

    def start(self, kind, path=None, fps=30):
        import imageio
        os.makedirs(CAPTURES, exist_ok=True)
        self.kind = kind
        self.path = path or os.path.join(CAPTURES, time.strftime("rec_%Y%m%d_%H%M%S.") + kind)
        self.n = 0
        if kind == "mp4":
            self.writer = imageio.get_writer(self.path, fps=fps, codec="libx264", quality=8,
                                             macro_block_size=8)
        else:
            self.gif = []
            self.writer = True

    def add(self, surf):
        if not self.writer:
            return
        self.n += 1
        if self.kind == "mp4":
            self.writer.append_data(self._arr(surf))
        elif self.n % 2 == 0 and len(self.gif) < 450:          # 15 fps, half size
            small = pygame.transform.smoothscale(surf, (surf.get_width() // 2, surf.get_height() // 2))
            self.gif.append(self._arr(small))

    def stop(self):
        if not self.writer:
            return None
        if self.kind == "mp4":
            self.writer.close()
        else:
            import imageio
            imageio.mimsave(self.path, self.gif, duration=1 / 15.0, loop=0)
            self.gif = []
        self.writer = None
        return self.path

    @property
    def active(self):
        return bool(self.writer)


class Button:
    def __init__(self, rect, label, action, active=None):
        self.rect = pygame.Rect(rect)
        self.label = label
        self.action = action
        self.active = active              # callable -> bool (highlight) or None

    def draw(self, surf, mouse):
        on = self.active() if self.active else False
        hot = self.rect.collidepoint(mouse)
        col = BLUE if on else (PANEL_HI if not hot else (56, 64, 82))
        pygame.draw.rect(surf, col, self.rect, border_radius=7)
        lab = self.label() if callable(self.label) else self.label
        text(surf, lab, self.rect.center, 13, INK, bold=on, anchor="c")


class App:
    def __init__(self, headless=False):
        pygame.init()
        # SCALED keeps the 1360x800 layout and lets SDL fit it to small laptops
        flags = 0 if headless else (pygame.SCALED | pygame.RESIZABLE)
        self.screen = pygame.display.set_mode((W, H), flags)
        pygame.display.set_caption("AGV digital twin - grid_nav demo")
        self.cfg = DEFAULT
        self.rows, self.cols = grid_nav.ROWS, grid_nav.COLS
        self.obstacles = {(1, 1), (2, 1)}
        self.start, self.start_heading, self.goal = (0, 0), grid_nav.S, (self.rows - 1, self.cols - 1)
        self.mode = "twin"
        self.level_i = 0
        self.seed = 1
        self.show_true = True
        self.show_belief = True
        self.show_plan = True
        self.planner_i = 0                 # index into missions.PLANNER_NAMES
        self.belief_i = 0
        self.dynamic = False
        self.viewer = None                 # results viewer: None or index of the chart
        self._charts = {}
        self.show_help = False
        self.playing = False
        self.speed_i = 2
        self.playhead = 0.0
        self.scrubbing = False
        self.hover = None
        self.toast = ("", 0.0)
        self.cap = Capture()
        self.running = True
        self.arena_rect = pygame.Rect(10, TOP + 8, W - PANEL_W - 20, H - TOP - TL_H - 16)
        self.tl_rect = pygame.Rect(16, H - TL_H + 30, W - 32, 26)
        self._buttons()
        self.rebuild()

    # ------------------------------------------------------------ simulation
    def rebuild(self, keep_playing=False):
        grid_nav.ROWS, grid_nav.COLS = self.rows, self.cols
        self.obstacles = {n for n in self.obstacles if grid_nav.in_grid(n) and n != self.start}
        self.obstacles.discard(self.goal) if self.dynamic else None
        planner = missions.PLANNER_NAMES[self.planner_i]
        kw = {}
        if self.dynamic:
            # half of the obstacles wander, the rest may vanish and come back.
            kw["dynamics"] = dict(walkers=(len(self.obstacles) + 1) // 2, p_move=0.5, p_flicker=0.25)
            if planner not in ("gridnav", "explore"):
                kw.update(expiry_s=45.0, patience=3)       # navigate_plus copes; grid_nav is shown as it is
        self.spec = missions.Spec(self.rows, self.cols, self.obstacles, self.start, self.start_heading,
                                  self.goal, planner, missions.BELIEF_NAMES[self.belief_i],
                                  noise=noise_level(LEVELS[self.level_i]), seed=self.seed, cfg=self.cfg,
                                  trust_map=not self.dynamic, **kw)
        self.out = missions.run(self.spec, self.mode, record=True)
        self.rec = self.out.rec
        self.view = ArenaView(self.arena_rect, self.cfg, self.rows, self.cols)
        self.runs = self.rec.state_runs()
        self.cmd_frames = [i for i, k, _ in self.rec.events if k in ("cmd", "sonar")]
        self.playhead = 0.0
        self.playing = keep_playing

    @property
    def frame_i(self):
        return max(0, min(len(self.rec.frames) - 1, int(self.playhead)))

    @property
    def at_end(self):
        return self.frame_i >= len(self.rec.frames) - 1

    def say(self, msg):
        self.toast = (msg, 2.5)

    # ------------------------------------------------------------ actions
    def toggle_play(self):
        if self.at_end:
            self.playhead = 0.0
        self.playing = not self.playing

    def restart(self):
        self.playhead = 0.0
        self.playing = True

    def step_cmd(self, d):
        self.playing = False
        i = self.frame_i
        if d > 0:
            nxt = [f for f in self.cmd_frames if f > i]
            self.playhead = nxt[0] if nxt else len(self.rec.frames) - 1
        else:
            prv = [f for f in self.cmd_frames if f < i]
            self.playhead = prv[-1] if prv else 0

    def step_frame(self, d):
        self.playing = False
        self.playhead = max(0, min(len(self.rec.frames) - 1, self.frame_i + d))

    def set_mode(self, mode=None):
        self.mode = mode or ("grid" if self.mode == "twin" else "twin")
        self.rebuild()

    def next_planner(self, i=None):
        self.planner_i = (self.planner_i + 1) % len(missions.PLANNER_NAMES) if i is None else i
        self.rebuild()
        self.say("planner: " + missions.PLANNER_LABEL[missions.PLANNER_NAMES[self.planner_i]])

    def next_belief(self):
        self.belief_i = (self.belief_i + 1) % len(missions.BELIEF_NAMES)
        self.rebuild()
        self.say("belief model: " + missions.BELIEF_LABEL[missions.BELIEF_NAMES[self.belief_i]])

    def toggle_dynamic(self):
        self.dynamic = not self.dynamic
        self.rebuild()
        self.say("dynamic obstacles ON" if self.dynamic else "static world")

    def chart_files(self):
        return sorted(glob.glob(os.path.join(HERE, "results", "*.png")))

    def toggle_viewer(self):
        self.viewer = None if self.viewer is not None else 0
        self.playing = False

    def set_level(self, i):
        self.level_i = max(0, min(len(LEVELS) - 1, i))
        self.rebuild()
        self.say("noise level %g" % LEVELS[self.level_i])

    def reseed(self):
        self.seed += 1
        self.rebuild()
        self.say("noise seed %d" % self.seed)

    def randomize(self, seed=None):
        rng = random.Random(seed if seed is not None else time.time())
        grid_nav.ROWS, grid_nav.COLS = self.rows, self.cols
        n = max(1, round(self.rows * self.cols * rng.uniform(0.15, 0.3)))
        self.obstacles = sim_core.random_obstacles(n, self.start, rng.random()) - {self.goal}
        self.rebuild()

    def resize_grid(self, dr, dc):
        self.rows = max(2, min(8, self.rows + dr))
        self.cols = max(2, min(8, self.cols + dc))
        self.start = (min(self.start[0], self.rows - 1), min(self.start[1], self.cols - 1))
        self.goal = (self.rows - 1, self.cols - 1)
        if self.goal == self.start:
            self.start = (0, 0)
        self.rebuild()
        self.say("grid %d x %d" % (self.rows, self.cols))

    def edit(self, node, button, shift):
        if button == 3:                                 # right click: goal
            if node != self.start:
                self.goal = node
        elif shift or button == 2:                      # start
            if node != self.goal:
                self.start = node
                self.obstacles.discard(node)
        elif node != self.start:                        # obstacle toggle
            self.obstacles ^= {node}
        self.rebuild()

    def screenshot(self, path=None):
        p = self.cap.shot(self.screen, path)
        self.say("saved " + os.path.basename(p))
        return p

    def toggle_rec(self, kind):
        if self.cap.active:
            p = self.cap.stop()
            self.say("saved " + os.path.basename(p))
        else:
            try:
                self.cap.start(kind)
                self.say("recording %s ..." % kind.upper())
            except Exception as e:                      # imageio / ffmpeg missing
                self.say("cannot record: %s" % e)

    # ------------------------------------------------------------ input
    def _buttons(self):
        x0, y0 = W - PANEL_W + 14, H - TL_H - 154
        bw, bh, g = 69, 30, 5
        pl = lambda: missions.PLANNER_LABEL[missions.PLANNER_NAMES[self.planner_i]]
        bl = lambda: missions.BELIEF_LABEL[missions.BELIEF_NAMES[self.belief_i]]
        spec = [
            (lambda: "Pause" if self.playing else "Run", self.toggle_play, None),
            ("Step", lambda: self.step_cmd(1), None),
            ("Restart", self.restart, None),
            (lambda: "Speed %gx" % SPEEDS[self.speed_i], lambda: self.set_speed(self.speed_i + 1, wrap=True), None),
            ("Shot", self.screenshot, None),
            ("Twin", lambda: self.set_mode("twin"), lambda: self.mode == "twin"),
            ("Grid", lambda: self.set_mode("grid"), lambda: self.mode == "grid"),
            ("TRUE", lambda: setattr(self, "show_true", not self.show_true), lambda: self.show_true),
            ("BELIEF", lambda: setattr(self, "show_belief", not self.show_belief), lambda: self.show_belief),
            ("Expand", lambda: setattr(self, "show_plan", not self.show_plan), lambda: self.show_plan),
            ("Random", self.randomize, None),
            (lambda: "Noise %g" % LEVELS[self.level_i], lambda: self.set_level((self.level_i + 1) % len(LEVELS)), lambda: self.level_i > 0),
            ("Dynamic", self.toggle_dynamic, lambda: self.dynamic),
            ("Results", self.toggle_viewer, None),
            (lambda: "Stop" if self.cap.active else "Record", lambda: self.toggle_rec("mp4"), lambda: self.cap.active),
        ]
        self.buttons = []
        for i, (lab, act, on) in enumerate(spec):
            r = (x0 + (i % 5) * (bw + g), y0 + (i // 5) * (bh + g), bw, bh)
            self.buttons.append(Button(r, lab, act, on))
        wide = (5 * bw + 4 * g - g) // 2
        self.buttons.append(Button((x0, y0 + 3 * (bh + g), wide, bh), lambda: "Planner: " + pl(), self.next_planner, None))
        self.buttons.append(Button((x0 + wide + g, y0 + 3 * (bh + g), wide, bh), lambda: "Belief: " + bl(), self.next_belief, None))

    def set_speed(self, i, wrap=False):
        self.speed_i = i % len(SPEEDS) if wrap else max(0, min(len(SPEEDS) - 1, i))

    def scrub_to(self, x):
        u = (x - self.tl_rect.x) / self.tl_rect.w
        self.playhead = max(0.0, min(1.0, u)) * (len(self.rec.frames) - 1)

    def on_event(self, e):
        if e.type == pygame.QUIT:
            self.running = False
        elif e.type == pygame.KEYDOWN:
            k = e.key
            if self.viewer is not None:                 # results viewer has its own keys
                n = max(1, len(self.chart_files()))
                if k in (pygame.K_TAB, pygame.K_ESCAPE):
                    self.viewer = None
                elif k in (pygame.K_RIGHT, pygame.K_SPACE):
                    self.viewer = (self.viewer + 1) % n
                elif k == pygame.K_LEFT:
                    self.viewer = (self.viewer - 1) % n
                elif k == pygame.K_p:
                    self.screenshot()
                return
            if k == pygame.K_ESCAPE:
                self.running = False
            elif k == pygame.K_TAB:
                self.toggle_viewer()
            elif k == pygame.K_k:
                self.next_planner()
            elif k == pygame.K_j:
                self.next_belief()
            elif k == pygame.K_d:
                self.toggle_dynamic()
            elif k == pygame.K_x:
                self.show_plan = not self.show_plan
            elif k == pygame.K_SPACE:
                self.toggle_play()
            elif k == pygame.K_r:
                self.restart()
            elif k == pygame.K_RIGHT:
                self.step_cmd(1)
            elif k == pygame.K_LEFT:
                self.step_cmd(-1)
            elif k == pygame.K_PERIOD:
                self.step_frame(1)
            elif k == pygame.K_COMMA:
                self.step_frame(-1)
            elif k == pygame.K_UP:
                self.set_speed(self.speed_i + 1)
            elif k == pygame.K_DOWN:
                self.set_speed(self.speed_i - 1)
            elif k == pygame.K_m:
                self.set_mode()
            elif k == pygame.K_t:
                self.show_true = not self.show_true
            elif k == pygame.K_b:
                self.show_belief = not self.show_belief
            elif k == pygame.K_n:
                self.randomize()
            elif k == pygame.K_c:
                self.obstacles = set()
                self.rebuild()
            elif k == pygame.K_s:
                self.reseed()
            elif k == pygame.K_h:
                self.show_help = not self.show_help
            elif k == pygame.K_p:
                self.screenshot()
            elif k == pygame.K_v:
                self.toggle_rec("mp4")
            elif k == pygame.K_g:
                self.toggle_rec("gif")
            elif k in (pygame.K_q, pygame.K_e):
                self.start_heading = (self.start_heading + (1 if k == pygame.K_e else 3)) % 4
                self.rebuild()
            elif k == pygame.K_LEFTBRACKET:
                self.resize_grid(0, -1)
            elif k == pygame.K_RIGHTBRACKET:
                self.resize_grid(0, 1)
            elif k == pygame.K_MINUS:
                self.resize_grid(-1, 0)
            elif k == pygame.K_EQUALS:
                self.resize_grid(1, 0)
            elif pygame.K_0 <= k <= pygame.K_6:
                self.set_level(k - pygame.K_0)
        elif e.type == pygame.MOUSEBUTTONDOWN:
            if e.button in (4, 5):
                return
            if self.viewer is not None:
                self.viewer = (self.viewer + 1) % max(1, len(self.chart_files())) if e.button == 1 else None
                return
            for b in self.buttons:
                if b.rect.collidepoint(e.pos) and e.button == 1:
                    b.action()
                    return
            if self.tl_rect.inflate(0, 24).collidepoint(e.pos) and e.button == 1:
                self.scrubbing = True
                self.playing = False
                self.scrub_to(e.pos[0])
                return
            node = self.view.node_at(e.pos) if self.arena_rect.collidepoint(e.pos) else None
            if node is not None:
                self.edit(node, e.button, bool(pygame.key.get_mods() & pygame.KMOD_SHIFT))
        elif e.type == pygame.MOUSEBUTTONUP:
            self.scrubbing = False
        elif e.type == pygame.MOUSEMOTION:
            if self.scrubbing:
                self.scrub_to(e.pos[0])
            self.hover = self.view.node_at(e.pos) if self.arena_rect.collidepoint(e.pos) else None

    # ------------------------------------------------------------ update/draw
    def update(self, dt):
        if self.playing:
            self.playhead += dt / self.rec.dt * SPEEDS[self.speed_i]
            if self.playhead >= len(self.rec.frames) - 1:
                self.playhead = len(self.rec.frames) - 1
                self.playing = False
        if self.toast[1] > 0:
            self.toast = (self.toast[0], self.toast[1] - dt)

    def draw(self):
        s = self.screen
        s.fill(BG)
        i = self.frame_i
        f = self.rec.frames[i]
        self.view.draw(s, self.rec, i, self.show_true, self.show_belief, self.hover, self.show_plan)
        self._top(s, i)
        self._panel(s, i, f)
        self._timeline(s, i)
        if self.show_help:
            self._help(s)
        if self.viewer is not None:
            self._viewer(s)
        if self.toast[1] > 0:
            r = text(s, self.toast[0], (self.arena_rect.centerx, self.arena_rect.bottom - 26), 15, INK, bold=True, anchor="c")
            pygame.draw.rect(s, (0, 0, 0), r.inflate(22, 12), border_radius=8)
            text(s, self.toast[0], r.center, 15, INK, bold=True, anchor="c")
        if self.cap.active:
            pygame.draw.circle(s, RED, (self.arena_rect.x + 18, self.arena_rect.y + 18), 7)
            text(s, "REC", (self.arena_rect.x + 32, self.arena_rect.y + 18), 13, RED, bold=True, anchor="ml")

    def _status(self, i):
        if i == 0 and not self.playing:
            return "READY"
        return self.rec.outcome if self.at_end else "RUNNING"

    def _top(self, s, i):
        pygame.draw.rect(s, PANEL, (0, 0, W, TOP))
        text(s, "AGV DIGITAL TWIN", (16, TOP // 2), 17, INK, bold=True, anchor="ml")
        text(s, "planner %s   belief %s   %s" % (
            missions.PLANNER_LABEL[self.spec.planner], missions.BELIEF_LABEL[self.spec.belief],
            "DYNAMIC world" if self.dynamic else "static world"), (196, TOP // 2 + 1), 13,
            GOLD if self.dynamic else MUTED, anchor="ml")
        x = 560
        for lab, on in (("TWIN continuous", self.mode == "twin"), ("GRID abstract", self.mode == "grid")):
            r = pygame.Rect(x, 9, 132, 28)
            pygame.draw.rect(s, BLUE if on else PANEL_HI, r, border_radius=14)
            text(s, lab, r.center, 13, INK if on else MUTED, bold=on, anchor="c")
            x += 138
        st = self._status(i)
        col = OUT_COLOR.get(st, RED)
        r = pygame.Rect(W - 190, 8, 174, 30)
        pygame.draw.rect(s, col, r, border_radius=15)
        text(s, st.replace("_", " "), r.center, 15, (12, 14, 18), bold=True, anchor="c")
        text(s, "%dx%d  noise %g  seed %d" % (self.rows, self.cols, LEVELS[self.level_i], self.seed),
             (W - 204, TOP // 2), 13, MUTED, anchor="mr")

    def _panel(self, s, i, f):
        x0 = W - PANEL_W
        pygame.draw.rect(s, PANEL, (x0, TOP + 8, PANEL_W - 10, H - TOP - TL_H - 16), border_radius=12)
        x, y = x0 + 16, TOP + 20
        st = self.rec.stats_at(i)

        def head(label):
            nonlocal y
            text(s, label, (x, y), 11, MUTED, bold=True)
            y += 17

        # --- time + state
        text(s, "%6.2f s" % f.t, (x, y - 4), 30, INK, bold=True, mono=True)
        text(s, "/ %.1f s" % self.rec.duration, (x + 150, y + 10), 13, MUTED, mono=True)
        chip = pygame.Rect(x0 + PANEL_W - 150, y, 124, 26)
        pygame.draw.rect(s, STATE_COLOR.get(f.state, RED), chip, border_radius=6)
        text(s, f.state, chip.center, 13, (12, 14, 18), bold=True, anchor="c")
        y += 40
        hd = grid_nav.HEADING_NAMES[f.heading] if f.heading is not None else "?"
        text(s, "believes node %s facing %s" % (f.node, hd), (x, y), 13, INK, mono=True)
        y += 18
        text(s, "true pose  x %6.1f  y %6.1f cm  %5.1f deg" % (f.x, f.y, math.degrees(f.th) % 360), (x, y), 13, MUTED, mono=True)
        y += 26

        # --- IR bar
        head("IR LINE SENSORS   (GPIO 34 32 33 25 27, LOW = on tape)")
        if f.bits is None:
            text(s, "not simulated in grid mode", (x, y + 4), 13, MUTED)
        else:
            n = sum(f.bits)
            err = sum(w for w, b in zip(self.cfg.SENSOR_WEIGHTS, f.bits) if b) / n if n else 0.0
            for k, on in enumerate(f.bits):
                c = (x + 14 + k * 34, y + 13)
                if on:
                    render.disc(s, (60, 255, 130, 60), c, 14)
                render.disc(s, (90, 255, 150) if on else (58, 64, 78), c, 10)
            text(s, "n = %d   error %+.2f" % (n, err), (x + 190, y + 5), 13, INK, mono=True)
            if is_junction(f.bits, self.cfg):
                text(s, "JUNCTION", (x + 190, y + 21), 11, GOLD, bold=True)
        y += 38

        # --- motors
        head("MOTORS   (TB6612FNG duty, -%d .. +%d)" % (self.cfg.MAX_PWM, self.cfg.MAX_PWM))
        for lab, v in (("L", f.pl), ("R", f.pr)):
            bar = pygame.Rect(x + 22, y, 250, 12)
            pygame.draw.rect(s, PANEL_HI, bar, border_radius=4)
            mid = bar.centerx
            wpx = int(v / self.cfg.MAX_PWM * bar.w / 2)
            if wpx:
                pygame.draw.rect(s, BLUE if v > 0 else ORANGE, (min(mid, mid + wpx), y, abs(wpx), 12), border_radius=3)
            pygame.draw.line(s, MUTED, (mid, y - 2), (mid, y + 13), 1)
            text(s, lab, (x, y - 2), 13, MUTED, bold=True)
            text(s, "%4d" % v, (x + 284, y - 3), 13, INK, mono=True)
            y += 18
        y += 8

        # --- sonar
        head("SONAR   (HC-SR04, blocked if <= %g cm)" % self.cfg.SONAR_BLOCK_CM)
        pings = self.rec.upto("sonar", i)
        if f.sonar is not None:
            d, hit = f.sonar
            text(s, "pinging ...  %s" % ("%.1f cm" % d if d < 900 else "no echo"), (x, y), 13, INK, mono=True)
            text(s, "BLOCKED" if hit else "clear", (x + 250, y), 13, RED if hit else GREEN, bold=True)
        elif pings:
            ahead, hit, d = pings[-1]
            dtxt = "%.1f cm" % d if d < 900 else "no echo"
            text(s, "node %s:  %s" % (ahead, dtxt), (x, y), 13, INK, mono=True)
            text(s, "BLOCKED" if hit else "clear", (x + 250, y), 13, RED if hit else GREEN, bold=True)
        else:
            text(s, "no check yet", (x, y), 13, MUTED)
        y += 28

        # --- stats
        head("MISSION")
        cells = (("F moves", st["moves"]), ("turns", st["turns"]), ("sonar", st["sonar"]),
                 ("blocked", st["learned"]), ("plans", st["plans"]), ("cm", "%.0f" % f.odo))
        for k, (lab, v) in enumerate(cells):
            cx = x + k * 62
            text(s, str(v), (cx, y), 22, INK, bold=True, mono=True)
            text(s, lab, (cx, y + 26), 11, MUTED)
        y += 52

        # --- command log
        head("COMMAND LOG")
        phase = self.rec.last("phase", i)
        if phase:
            text(s, "phase: " + phase, (x + 110, y - 17), 11, GOLD, bold=True)
        cx, cy = x, y
        for k, c in enumerate(st["cmds"][-30:]):
            r = pygame.Rect(cx, cy, 20, 20)
            pygame.draw.rect(s, CMD_COLOR[c], r, border_radius=4)
            text(s, c, r.center, 12, (12, 14, 18), bold=True, anchor="c")
            cx += 24
            if cx > x0 + PANEL_W - 50:
                cx, cy = x, cy + 24
        if self.at_end and self.rec.detail:
            text(s, self.rec.detail, (x0 + PANEL_W - 26, y - 17), 11, RED, bold=True, anchor="tr")
        self._minimaps(s, i, f, x, H - TL_H - 298)

        mouse = pygame.mouse.get_pos()
        for b in self.buttons:
            b.draw(s, mouse)
        text(s, "H = keys and mouse help", (x0 + PANEL_W - 26, TOP + 62), 11, MUTED, anchor="tr")

    def _minimaps(self, s, i, f, x, y):
        """TRUE map next to the robot's BELIEF map (what it has learned so far)."""
        rec = self.rec
        belief = rec.belief_at(i)
        truth = rec.obstacles_at(i)
        cleared = {a for a, hit, _ in rec.upto("sonar", i) if not hit}
        visited = {rec.start} | {rec.frames[fi].node for fi, k, _ in rec.events if k == "cmd" and fi <= i}
        size = 104
        cell = min(size / max(1, rec.cols - 1), size / max(1, rec.rows - 1), 44)
        for m, title in enumerate(("TRUE MAP (hidden from robot)", "BELIEF MAP (learned by sonar)")):
            bx = x + m * 190
            text(s, title, (bx, y), 11, MUTED, bold=True)
            ox = bx + 14 + (size - cell * (rec.cols - 1)) / 2
            oy = y + 26 + (size - cell * (rec.rows - 1)) / 2
            P = lambda n: (ox + n[1] * cell, oy + n[0] * cell)
            for r in range(rec.rows):
                pygame.draw.line(s, (70, 78, 94), P((r, 0)), P((r, rec.cols - 1)), 3)
            for c in range(rec.cols):
                pygame.draw.line(s, (70, 78, 94), P((0, c)), P((rec.rows - 1, c)), 3)
            rad = max(3, min(9, cell * 0.22))
            for r in range(rec.rows):
                for c in range(rec.cols):
                    n, p = (r, c), P((r, c))
                    if m == 0:
                        blocked, known = n in truth, True
                    else:
                        blocked, known = n in belief, n in belief or n in cleared or n in visited
                    if blocked:
                        q = pygame.Rect(0, 0, rad * 2.2, rad * 2.2)
                        q.center = p
                        pygame.draw.rect(s, render.CARD if m == 0 else RED, q, border_radius=2)
                    elif not known:
                        render.disc(s, (52, 58, 72), p, rad)
                        if rad >= 6:
                            text(s, "?", p, 10, MUTED, bold=True, anchor="c")
                    else:
                        render.disc(s, (96, 190, 255) if (m == 1 and n in visited) else (150, 160, 178), p, rad * 0.75)
                    if n == rec.goal:
                        render.ring(s, GOLD, p, rad + 4, 2)
                    if n == rec.start:
                        render.ring(s, GREEN, p, rad + 4, 2)
            if f.node is not None:
                p = P(f.node) if m == 1 else (ox + f.x / rec.spacing * cell, oy + f.y / rec.spacing * cell)
                th = f.th if m == 0 else recording.heading_angle(f.heading)
                tip = (p[0] + 9 * math.cos(th), p[1] + 9 * math.sin(th))
                l = (p[0] + 6 * math.cos(th + 2.5), p[1] + 6 * math.sin(th + 2.5))
                rr = (p[0] + 6 * math.cos(th - 2.5), p[1] + 6 * math.sin(th - 2.5))
                render.poly(s, (255, 255, 255), [tip, l, rr])

    def _timeline(self, s, i):
        tl = self.tl_rect
        pygame.draw.rect(s, PANEL, (0, H - TL_H, W, TL_H))
        n = max(1, len(self.rec.frames) - 1)
        text(s, "TIMELINE", (tl.x, tl.y - 25), 11, MUTED, bold=True)
        lx = tl.x + 90
        for name in ("FOLLOW", "CREEP", "TURN_BLIND", "TURN_SEARCH", "SONAR", "SETTLE"):
            pygame.draw.rect(s, STATE_COLOR[name], (lx, tl.y - 24, 10, 10), border_radius=2)
            r = text(s, name.lower().replace("_", " "), (lx + 15, tl.y - 26), 11, MUTED)
            lx = r.right + 16
        pygame.draw.rect(s, PANEL_HI, tl, border_radius=5)
        for a, b, state in self.runs:
            xa = tl.x + a / n * tl.w
            xb = tl.x + (b + 1) / n * tl.w
            pygame.draw.rect(s, STATE_COLOR.get(state, RED), (xa, tl.y, max(1, min(xb, tl.right) - xa), tl.h))
        for fi, kind, data in self.rec.events:
            xe = tl.x + fi / n * tl.w
            if kind == "learn":
                pygame.draw.polygon(s, RED, [(xe, tl.bottom + 3), (xe - 6, tl.bottom + 13), (xe + 6, tl.bottom + 13)])
            elif kind == "cmd":
                text(s, data, (xe - 3, tl.bottom + 3), 11, CMD_COLOR[data], bold=True, mono=True, anchor="tr")
        dim = pygame.Surface((tl.w, tl.h), pygame.SRCALPHA)
        xp = int(i / n * tl.w)
        dim.fill((10, 12, 16, 150), (xp, 0, tl.w - xp, tl.h))
        s.blit(dim, tl)
        px = tl.x + xp
        pygame.draw.line(s, INK, (px, tl.y - 5), (px, tl.bottom + 5), 2)
        pygame.draw.circle(s, INK, (px, tl.y - 6), 5)

    def _viewer(self, s):
        """Results viewer: the charts that experiments.py wrote to results/."""
        s.fill(BG)
        files = self.chart_files()
        if not files:
            text(s, "No charts yet.", (W // 2, H // 2 - 20), 22, INK, bold=True, anchor="c")
            text(s, "Run:  python simulation/experiments.py   (then press TAB again)", (W // 2, H // 2 + 16), 15, MUTED, anchor="c")
            return
        self.viewer %= len(files)
        path = files[self.viewer]
        if path not in self._charts:
            img = pygame.image.load(path).convert()
            k = min((W - 40) / img.get_width(), (H - 90) / img.get_height())
            self._charts[path] = pygame.transform.smoothscale(img, (int(img.get_width() * k), int(img.get_height() * k)))
        img = self._charts[path]
        s.blit(img, img.get_rect(center=(W // 2, (H - 50) // 2 + 44)))
        text(s, "RESULTS  %d / %d   %s" % (self.viewer + 1, len(files), os.path.basename(path)), (20, 22), 16, INK, bold=True, anchor="ml")
        text(s, "left / right or click = next chart     TAB = back     tables: simulation/results/*.md", (W - 20, 22), 13, MUTED, anchor="mr")

    def _help(self, s):
        box = pygame.Rect(0, 0, 430, 36 + len(HELP) * 22)
        box.center = self.arena_rect.center
        sh = pygame.Surface(box.size, pygame.SRCALPHA)
        pygame.draw.rect(sh, (14, 16, 22, 235), sh.get_rect(), border_radius=14)
        s.blit(sh, box)
        y = box.y + 18
        for k, d in HELP:
            text(s, k, (box.x + 24, y), 14, GOLD, bold=True, mono=True)
            text(s, d, (box.x + 170, y), 14, INK)
            y += 22

    # ------------------------------------------------------------ loops
    def frame(self, dt):
        for e in pygame.event.get():
            self.on_event(e)
        self.update(dt)
        self.draw()
        self.cap.add(self.screen)
        pygame.display.flip()

    def run(self):
        clock = pygame.time.Clock()
        while self.running:
            self.frame(min(0.05, clock.tick(60) / 1000.0))
        if self.cap.active:
            self.cap.stop()
        pygame.quit()

    def play_through(self, fps=30, hold=0.8, max_s=60.0):
        """Headless helper: play the current mission to the end at fixed dt."""
        self.restart()
        t = 0.0
        while self.playing and t < max_s:
            self.frame(1.0 / fps)
            t += 1.0 / fps
        for _ in range(int(hold * fps)):
            self.frame(1.0 / fps)
        return t


def demo(app, path, fps=30):
    """A scripted tour, recorded to `path` (.mp4 or .gif)."""
    names = missions.PLANNER_NAMES
    app.cap.start("gif" if path.endswith(".gif") else "mp4", path, fps)
    app.mode, app.obstacles, app.level_i, app.speed_i = "twin", {(1, 1), (2, 1)}, 0, 3
    app.rebuild()
    app.say("TWIN mode, unchanged grid_nav.navigate: obstacles are unknown to the robot")
    app.play_through(fps)
    app.rows, app.cols, app.goal, app.speed_i = 5, 6, (4, 5), 4
    app.planner_i = names.index("dstar")
    app.randomize(seed=11)
    app.say("D* Lite on 5 x 6: blue tiles = expanded nodes, numbers = steps to the goal")
    app.play_through(fps)
    app.planner_i = names.index("time")
    app.rebuild()
    app.say("TIME planner: costs measured on the twin, numbers = seconds from the robot")
    app.play_through(fps)
    app.planner_i, app.dynamic, app.speed_i = names.index("dstar"), True, 4
    app.rebuild()
    app.say("DYNAMIC world: obstacles move between hops, navigate_plus re-checks")
    app.play_through(fps)
    app.dynamic, app.mode, app.speed_i, app.planner_i = False, "grid", 5, names.index("explore")
    app.rebuild()
    app.say("GRID mode, EXPLORE: map everything, return, then the optimal run")
    app.play_through(fps)
    if app.chart_files():
        app.viewer = 0
        for k in range(len(app.chart_files())):
            app.viewer = k
            for _ in range(int(1.6 * fps)):
                app.frame(1.0 / fps)
        app.viewer = None
    return app.cap.stop()


def main(argv=None):
    ap = argparse.ArgumentParser(description="AGV simulator UI")
    ap.add_argument("--demo", metavar="FILE", help="record the scripted demo to .mp4 or .gif and exit")
    ap.add_argument("--shot", metavar="FILE", help="save one screenshot and exit")
    ap.add_argument("--frac", type=float, default=0.55, help="where in the mission --shot is taken (0..1)")
    ap.add_argument("--mode", choices=("twin", "grid"), default="twin")
    ap.add_argument("--noise", type=int, default=0, help="noise level index 0..6")
    a = ap.parse_args(argv)
    headless = bool(a.demo or a.shot)
    if headless and not os.environ.get("DISPLAY") and sys.platform.startswith("linux"):
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    app = App(headless)
    app.mode, app.level_i = a.mode, a.noise
    app.rebuild()
    if a.demo:
        print("demo saved:", demo(app, a.demo))
    elif a.shot:
        app.playhead = a.frac * (len(app.rec.frames) - 1)
        app.frame(0.0)
        print("screenshot saved:", app.cap.shot(app.screen, a.shot))
    else:
        app.run()


if __name__ == "__main__":
    main()
