# fleet_ui.py -- pygame front end for the fleet simulation.
#
#   python fleet_ui.py                          interactive window
#   python fleet_ui.py --demo fleet.mp4         scripted tour, recorded (works headless)
#   python fleet_ui.py --shot a.png --preset "small warehouse" --n 6
#
# Like sim_ui.py: a scenario is simulated in one go (fleet.FleetSim, grid mode or
# digital twins) and then played back, so pause / step / scrub are exact.
# What you see: 2-6 coloured AGVs, their reserved paths, the reservation heatmap
# (how many reserved steps lie on each node), the reservation table for the next
# steps, a live fleet dashboard and the job queue.

import argparse
import math
import os
import sys
import time

import pygame

from agv_config import DEFAULT, noise_level
import fleet
import fleet_tasks
import render
from render import (ArenaView, text, BG, PANEL, PANEL_HI, INK, MUTED, BLUE, ORANGE, GREEN, RED,
                    PURPLE, TEAL, GOLD, CARD, CARD_DARK)

HERE = os.path.dirname(os.path.abspath(__file__))
CAPTURES = os.path.join(HERE, "captures")
W, H = 1360, 848
TOP, PANEL_W, TL_H = 46, 446, 70
SPEEDS = (0.5, 1, 2, 4, 8, 16, 32)
AGV_COLORS = ((66, 135, 245), (245, 150, 50), (52, 199, 110), (160, 120, 245), (40, 190, 190), (235, 95, 160))
STATUS_COLOR = {"OK": GREEN, "PARTIAL": GOLD, "RUNNING": BLUE, "READY": MUTED}
LABEL_COLOR = {"IDLE": MUTED, "DONE": GREEN, "WAIT": GOLD, "LOAD": TEAL, "UNLOAD": PURPLE, "HELD": RED,
               "NO_PATH": RED, "MOVE": BLUE}
JOB_COLOR = {"WAITING": (58, 64, 78), "QUEUED": (150, 160, 178), "DONE": GREEN, "FAILED": RED}
HELP = [
    ("SPACE", "run / pause"), ("R", "restart"), ("← →", "previous / next fleet step"), ("↑ ↓", "playback speed"),
    ("1 - 6", "scenario preset"), ("K", "planner: prioritized / CBS / independent"),
    ("B", "belief maps: shared / private"), ("A", "allocation: Hungarian / greedy"),
    ("M", "grid mode / digital twins"), ("- =", "fewer / more AGVs"), ("N", "new seed (layout, jobs)"),
    ("0 - 3", "(with SHIFT) sensor noise level, twin mode"),
    ("H", "reservation heatmap"), ("P", "planned paths"), ("T", "true (hidden) obstacles"),
    ("S", "screenshot"), ("V  G", "record MP4 / GIF"), ("drag timeline", "scrub"), ("F1", "this help"),
]


class Capture:
    def __init__(self):
        self.writer, self.kind, self.path, self.gif, self.n = None, None, None, [], 0

    @staticmethod
    def _arr(surf):
        return pygame.surfarray.array3d(surf).swapaxes(0, 1)

    def shot(self, surf, path=None):
        os.makedirs(CAPTURES, exist_ok=True)
        path = path or os.path.join(CAPTURES, time.strftime("fleet_%Y%m%d_%H%M%S.png"))
        pygame.image.save(surf, path)
        return path

    def start(self, kind, path=None, fps=30):
        import imageio
        os.makedirs(CAPTURES, exist_ok=True)
        self.kind, self.n = kind, 0
        self.path = path or os.path.join(CAPTURES, time.strftime("fleet_%Y%m%d_%H%M%S.") + kind)
        if kind == "mp4":
            self.writer = imageio.get_writer(self.path, fps=fps, codec="libx264", quality=8, macro_block_size=8)
        else:
            self.gif, self.writer = [], True

    def add(self, surf):
        if not self.writer:
            return
        self.n += 1
        if self.kind == "mp4":
            self.writer.append_data(self._arr(surf))
        elif self.n % 2 == 0 and len(self.gif) < 450:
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
        self.rect, self.label, self.action, self.active = pygame.Rect(rect), label, action, active

    def draw(self, surf, mouse):
        on = self.active() if self.active else False
        hot = self.rect.collidepoint(mouse)
        pygame.draw.rect(surf, BLUE if on else ((56, 64, 82) if hot else PANEL_HI), self.rect, border_radius=7)
        lab = self.label() if callable(self.label) else self.label
        text(surf, lab, self.rect.center, 12, INK, bold=on, anchor="c")


class FleetView(ArenaView):
    """ArenaView + the things only a fleet needs."""

    def tile(self, layer, node, color, frac=0.40, width=0):
        p = self.node_px(node)
        half = self.cfg.NODE_SPACING_CM * frac * self.scale
        pygame.draw.rect(layer, color, (p[0] - half - self.rect.x, p[1] - half - self.rect.y, 2 * half, 2 * half),
                         width, border_radius=6)

    def heatmap(self, surf, heat):
        if not heat:
            return
        layer = pygame.Surface(self.rect.size, pygame.SRCALPHA)
        top = max(heat.values())
        for n, v in heat.items():
            u = v / top
            self.tile(layer, n, (245, int(190 - 120 * u), int(70 - 30 * u), int(30 + 165 * u)))
        surf.blit(layer, self.rect)
        if self.scale * self.cfg.NODE_SPACING_CM * 0.4 >= 26:
            for n, v in heat.items():
                p = self.node_px(n)
                half = self.cfg.NODE_SPACING_CM * 0.40 * self.scale
                text(surf, str(v), (p[0] + half - 4, p[1] - half + 2), 11, (255, 255, 255), bold=True, mono=True, anchor="tr")

    def shelf(self, surf, node):
        cx, cy = self.node_px(node)
        h = self.cfg.OBSTACLE_CM / 2 * self.scale
        box = pygame.Rect(cx - h, cy - h, 2 * h, 2 * h)
        pygame.draw.rect(surf, (72, 80, 98), box, border_radius=3)
        pygame.draw.rect(surf, (34, 38, 48), box, 2, border_radius=3)
        pygame.draw.line(surf, (110, 120, 140), (box.x + 3, box.centery), (box.right - 4, box.centery), 2)

    def station(self, surf, node, color, label):
        p = self.node_px(node)
        r = self.cfg.TAPE_W_CM * 1.05 * self.scale
        render.ring(surf, color, p, r, 3)
        tag = pygame.Rect(0, 0, 18, 18)
        tag.center = (p[0] - r * 0.95, p[1] - r * 0.95)
        pygame.draw.rect(surf, color, tag, border_radius=5)
        text(surf, label, tag.center, 12, (15, 18, 24), bold=True, anchor="c")

    def route(self, surf, nodes, color, k, n):
        """Remaining reserved path of AGV k, shifted sideways so routes that
        share a line stay visible."""
        if len(nodes) < 2:
            return
        off = (k - (n - 1) / 2.0) * 3.0
        pts = []
        for nd in nodes:
            p = self.node_px(nd)
            pts.append((p[0] + off, p[1] + off))
        dedup = [pts[0]]
        for p in pts[1:]:
            if p != dedup[-1]:
                dedup.append(p)
        for a, b in zip(dedup, dedup[1:]):
            render.dashed(surf, color, a, b, 9, 5, 3)
        end = dedup[-1]
        pygame.draw.rect(surf, color, (end[0] - 5, end[1] - 5, 10, 10), border_radius=2)

    def agv(self, surf, f, color, idx, carrying, detailed, crashed=False):
        c, k = self.cfg, self.scale
        fx, fy = math.cos(f.th), math.sin(f.th)
        rx, ry = -fy, fx

        def P(a, b):
            return self.px(f.x + a * fx + b * rx, f.y + a * fy + b * ry)

        hw = c.BODY_W_CM / 2
        body = [P(c.FRONT_CM, -hw), P(c.FRONT_CM, hw), P(-c.REAR_CM, hw), P(-c.REAR_CM, -hw)]
        render.poly(surf, (0, 0, 0, 60), [(x + 3, y + 4) for x, y in body])
        tw, wr = c.TRACK_CM / 2, c.WHEEL_D_CM / 2
        for side in (-1, 1):
            y0 = side * tw
            render.poly(surf, (22, 22, 26), [P(wr, y0 - c.WHEEL_W_CM / 2), P(wr, y0 + c.WHEEL_W_CM / 2),
                                             P(-wr, y0 + c.WHEEL_W_CM / 2), P(-wr, y0 - c.WHEEL_W_CM / 2)])
        render.poly(surf, (*(RED if crashed else color), 225), body)
        pygame.draw.aalines(surf, (235, 240, 250), True, body)
        span = (c.IR_COUNT - 1) * c.IR_PITCH_CM / 2 + 1.1
        render.poly(surf, (16, 18, 22), [P(c.SENSOR_AHEAD_CM + 0.7, -span), P(c.SENSOR_AHEAD_CM + 0.7, span),
                                         P(c.SENSOR_AHEAD_CM - 0.7, span), P(c.SENSOR_AHEAD_CM - 0.7, -span)])
        if detailed and f.bits is not None and k >= 3.0:
            mid = (c.IR_COUNT - 1) / 2
            for i, on in enumerate(f.bits):
                render.disc(surf, (90, 255, 150) if on else (92, 100, 116), P(c.SENSOR_AHEAD_CM, (i - mid) * c.IR_PITCH_CM), 0.42 * k)
        for side in (-1, 1):
            p = P(c.SONAR_AHEAD_CM - 2.0, side * 1.3)
            render.disc(surf, (225, 230, 240), p, 0.8 * k)
            render.disc(surf, (50, 56, 68), p, 0.45 * k)
        if carrying:                                    # the load sits on the rear deck
            render.poly(surf, CARD, [P(-1.5, -3.6), P(-1.5, 3.6), P(-8.2, 3.6), P(-8.2, -3.6)])
            pygame.draw.aalines(surf, CARD_DARK, True, [P(-1.5, -3.6), P(-1.5, 3.6), P(-8.2, 3.6), P(-8.2, -3.6)])
        ctr = P(-1.2, 0) if not carrying else P(2.6, 0)
        render.disc(surf, (15, 18, 24), ctr, max(7, 2.2 * k))
        text(surf, str(idx + 1), ctr, max(11, int(3.2 * k)), (255, 255, 255), bold=True, anchor="c")


class App:
    def __init__(self, headless=False):
        pygame.init()
        flags = 0 if headless else (pygame.SCALED | pygame.RESIZABLE)
        self.screen = pygame.display.set_mode((W, H), flags)
        pygame.display.set_caption("AGV fleet - reservations, CBS, task allocation")
        self.cfg = DEFAULT
        self.preset_i, self.n_agents, self.seed = 5, 4, 1
        self.planner_i = self.belief_i = self.alloc_i = 0
        self.mode, self.noise_k = "grid", 0
        self.show_heat = self.show_paths = self.show_true = True
        self.show_help = False
        self.playing, self.speed_i, self.playhead = False, 3, 0.0
        self.scrubbing = False
        self.toast = ("", 0.0)
        self.cap = Capture()
        self.running = True
        self.arena_rect = pygame.Rect(10, TOP + 8, W - PANEL_W - 20, H - TOP - TL_H - 16)
        self.tl_rect = pygame.Rect(16, H - TL_H + 34, W - 32, 20)
        self._buttons()
        self.rebuild()

    # ------------------------------------------------------------ simulation
    def rebuild(self):
        name, make = fleet_tasks.PRESETS[self.preset_i]
        self.sc = make(self.n_agents, self.seed)
        self.sim = self.sc.build(planner=fleet.PLANNERS[self.planner_i], belief=fleet.BELIEFS[self.belief_i],
                                 allocation=fleet_tasks.ALLOCATIONS[self.alloc_i], mode=self.mode,
                                 seed=self.seed, record=True,
                                 noise=noise_level(self.noise_k) if self.mode == "twin" and self.noise_k else None)
        t0 = time.perf_counter()
        self.result = self.sim.run()
        self.wall = time.perf_counter() - t0
        self.rec = self.sim.rec
        self.view = FleetView(self.arena_rect, self.cfg, self.sc.rows, self.sc.cols)
        self.ticks = [i for i, k, _ in self.rec.events if k == "tick"]
        self.marks = [(i, k) for i, k, _ in self.rec.events if k in ("plan", "deadlock", "learn")]
        self.playhead, self.playing = 0.0, False

    @property
    def frame_i(self):
        return max(0, min(self.rec.nframes - 1, int(self.playhead)))

    @property
    def at_end(self):
        return self.frame_i >= self.rec.nframes - 1

    def say(self, msg, secs=2.5):
        self.toast = (msg, secs)

    # ------------------------------------------------------------ actions
    def toggle_play(self):
        if self.at_end:
            self.playhead = 0.0
        self.playing = not self.playing

    def restart(self):
        self.playhead, self.playing = 0.0, True

    def step(self, d):
        self.playing = False
        i = self.frame_i
        if d > 0:
            nxt = [f for f in self.ticks if f > i]
            self.playhead = nxt[0] if nxt else self.rec.nframes - 1
        else:
            prv = [f for f in self.ticks if f < i]
            self.playhead = prv[-1] if prv else 0

    def set_preset(self, i):
        self.preset_i = i % len(fleet_tasks.PRESETS)
        self.rebuild()
        self.say("%s: %s" % (self.sc.name, self.sc.note), 4.0)

    def cycle(self, attr, count, label):
        setattr(self, attr, (getattr(self, attr) + 1) % count)
        self.rebuild()
        self.say(label())

    def set_mode(self, mode=None):
        self.mode = mode or ("twin" if self.mode == "grid" else "grid")
        self.rebuild()
        self.say("digital twins: real line following, sonar sees the other bodies" if self.mode == "twin"
                 else "grid mode: abstract steps, times measured on the twin")

    def set_n(self, d):
        self.n_agents = max(2, min(6, self.n_agents + d))
        self.rebuild()
        self.say("%d AGVs" % self.sc.n)

    def reseed(self):
        self.seed += 1
        self.rebuild()
        self.say("seed %d" % self.seed)

    def screenshot(self, path=None):
        p = self.cap.shot(self.screen, path)
        self.say("saved " + os.path.basename(p))
        return p

    def toggle_rec(self, kind):
        if self.cap.active:
            self.say("saved " + os.path.basename(self.cap.stop()))
        else:
            try:
                self.cap.start(kind)
                self.say("recording %s ..." % kind.upper())
            except Exception as e:
                self.say("cannot record: %s" % e)

    def _buttons(self):
        x0, y0 = W - PANEL_W + 14, H - TL_H - 118
        bw, bh, g = 66, 28, 4
        self.buttons = []
        for k, (name, _f) in enumerate(fleet_tasks.PRESETS):
            self.buttons.append(Button((x0 + k * (bw + g), y0, bw, bh), ("%d " % (k + 1)) + name.split()[-1],
                                       lambda k=k: self.set_preset(k), lambda k=k: self.preset_i == k))
        pl = lambda: fleet.PLANNER_LABEL[fleet.PLANNERS[self.planner_i]].split()[0]
        row2 = [
            (lambda: "Pause" if self.playing else "Run", self.toggle_play, None),
            (lambda: "%gx" % SPEEDS[self.speed_i], lambda: self.set_speed(self.speed_i + 1, True), None),
            (lambda: pl(), lambda: self.cycle("planner_i", 3, lambda: "planner: " + fleet.PLANNER_LABEL[fleet.PLANNERS[self.planner_i]]), None),
            (lambda: fleet.BELIEFS[self.belief_i], lambda: self.cycle("belief_i", 2, lambda: "belief maps: " + fleet.BELIEFS[self.belief_i]), None),
            (lambda: fleet_tasks.ALLOCATIONS[self.alloc_i], lambda: self.cycle("alloc_i", 2, lambda: "allocation: " + fleet_tasks.ALLOCATIONS[self.alloc_i]), None),
            (lambda: "TWIN" if self.mode == "twin" else "grid", self.set_mode, lambda: self.mode == "twin"),
        ]
        row3 = [
            ("AGV -", lambda: self.set_n(-1), None), ("AGV +", lambda: self.set_n(1), None),
            ("Heat", lambda: setattr(self, "show_heat", not self.show_heat), lambda: self.show_heat),
            ("Paths", lambda: setattr(self, "show_paths", not self.show_paths), lambda: self.show_paths),
            ("Seed", self.reseed, None),
            (lambda: "Stop" if self.cap.active else "Record", lambda: self.toggle_rec("mp4"), lambda: self.cap.active),
        ]
        for r, row in enumerate((row2, row3)):
            for k, (lab, act, on) in enumerate(row):
                self.buttons.append(Button((x0 + k * (bw + g), y0 + (r + 1) * (bh + g), bw, bh), lab, act, on))

    def set_speed(self, i, wrap=False):
        self.speed_i = i % len(SPEEDS) if wrap else max(0, min(len(SPEEDS) - 1, i))

    def scrub_to(self, x):
        u = (x - self.tl_rect.x) / self.tl_rect.w
        self.playhead = max(0.0, min(1.0, u)) * (self.rec.nframes - 1)

    # ------------------------------------------------------------ input
    def on_event(self, e):
        if e.type == pygame.QUIT:
            self.running = False
        elif e.type == pygame.KEYDOWN:
            k = e.key
            shift = bool(e.mod & pygame.KMOD_SHIFT)
            if k == pygame.K_ESCAPE:
                self.running = False
            elif k == pygame.K_SPACE:
                self.toggle_play()
            elif k == pygame.K_r:
                self.restart()
            elif k == pygame.K_RIGHT:
                self.step(1)
            elif k == pygame.K_LEFT:
                self.step(-1)
            elif k == pygame.K_UP:
                self.set_speed(self.speed_i + 1)
            elif k == pygame.K_DOWN:
                self.set_speed(self.speed_i - 1)
            elif shift and pygame.K_0 <= k <= pygame.K_3:
                self.noise_k = k - pygame.K_0
                self.rebuild()
                self.say("sensor noise level %d (twin mode only)" % self.noise_k)
            elif pygame.K_1 <= k <= pygame.K_6:
                self.set_preset(k - pygame.K_1)
            elif k == pygame.K_k:
                self.cycle("planner_i", 3, lambda: "planner: " + fleet.PLANNER_LABEL[fleet.PLANNERS[self.planner_i]])
            elif k == pygame.K_b:
                self.cycle("belief_i", 2, lambda: "belief maps: " + fleet.BELIEFS[self.belief_i])
            elif k == pygame.K_a:
                self.cycle("alloc_i", 2, lambda: "allocation: " + fleet_tasks.ALLOCATIONS[self.alloc_i])
            elif k == pygame.K_m:
                self.set_mode()
            elif k == pygame.K_MINUS:
                self.set_n(-1)
            elif k == pygame.K_EQUALS:
                self.set_n(1)
            elif k == pygame.K_n:
                self.reseed()
            elif k == pygame.K_h:
                self.show_heat = not self.show_heat
            elif k == pygame.K_p:
                self.show_paths = not self.show_paths
            elif k == pygame.K_t:
                self.show_true = not self.show_true
            elif k == pygame.K_s:
                self.screenshot()
            elif k == pygame.K_v:
                self.toggle_rec("mp4")
            elif k == pygame.K_g:
                self.toggle_rec("gif")
            elif k == pygame.K_F1:
                self.show_help = not self.show_help
        elif e.type == pygame.MOUSEBUTTONDOWN and e.button == 1:
            for b in self.buttons:
                if b.rect.collidepoint(e.pos):
                    b.action()
                    return
            if self.tl_rect.inflate(0, 24).collidepoint(e.pos):
                self.scrubbing, self.playing = True, False
                self.scrub_to(e.pos[0])
        elif e.type == pygame.MOUSEBUTTONUP:
            self.scrubbing = False
        elif e.type == pygame.MOUSEMOTION and self.scrubbing:
            self.scrub_to(e.pos[0])

    # ------------------------------------------------------------ draw
    def update(self, dt):
        if self.playing:
            self.playhead += dt / self.rec.dt * SPEEDS[self.speed_i]
            if self.playhead >= self.rec.nframes - 1:
                self.playhead, self.playing = self.rec.nframes - 1, False
        if self.toast[1] > 0:
            self.toast = (self.toast[0], self.toast[1] - dt)

    def _state(self, i):
        """Everything the drawing code needs for frame i."""
        rec = self.rec
        snap = rec.last("tick", i) or self.sim_first
        beliefs = rec.last("belief", i, None)
        if beliefs is None:
            beliefs = (frozenset(rec.known),)
        jobs = {j[0]: j for j in snap.get("jobs", ())}
        return snap, beliefs, jobs

    @property
    def sim_first(self):
        return {"step": 0, "time": 0.0, "status": "RUNNING", "planner": fleet.PLANNERS[self.planner_i],
                "paths": [(a.start,) for a in self.sim.agents],
                "agents": [("IDLE", a.start, None, 0, 0, 0, 0, None) for a in self.sim.agents]}

    def draw(self):
        s = self.screen
        s.fill(BG)
        i = self.frame_i
        snap, beliefs, jobs = self._state(i)
        self._arena(s, i, snap, beliefs, jobs)
        self._top(s, i, snap)
        self._panel(s, i, snap, beliefs, jobs)
        self._timeline(s, i)
        if self.show_help:
            self._help(s)
        if self.toast[1] > 0:
            c = (self.arena_rect.centerx, self.arena_rect.bottom - 24)
            r = text(s, self.toast[0], c, 14, INK, bold=True, anchor="c")
            pygame.draw.rect(s, (0, 0, 0), r.inflate(22, 12), border_radius=8)
            text(s, self.toast[0], c, 14, INK, bold=True, anchor="c")
        if self.cap.active:
            pygame.draw.circle(s, RED, (self.arena_rect.x + 18, self.arena_rect.y + 18), 7)
            text(s, "REC", (self.arena_rect.x + 32, self.arena_rect.y + 18), 13, RED, bold=True, anchor="ml")

    def _arena(self, s, i, snap, beliefs, jobs):
        v, rec, sc = self.view, self.rec, self.sc
        s.blit(v.background(), v.rect)
        clip = s.get_clip()
        s.set_clip(v.rect)
        paths = snap["paths"]
        if self.show_heat:
            heat = {}
            for p in paths:
                for nd in p[1:]:
                    heat[nd] = heat.get(nd, 0) + 1
            v.heatmap(s, heat)
        known_any = set().union(*beliefs)
        for nd in sorted(rec.known):
            v.shelf(s, nd)
        for nd in sorted(rec.obstacles - rec.known):
            if nd in known_any:
                v.obstacle(s, nd, hidden=False)
                v.belief_mark(s, nd)
            elif self.show_true:
                v.obstacle(s, nd, hidden=True)
        for nd in sc.pickups:
            v.station(s, nd, TEAL, "P")
        for nd in sc.drops:
            v.station(s, nd, PURPLE, "D")
        for k, nd in enumerate(sc.homes or ()):
            p = v.node_px(nd)
            text(s, "home %d" % (k + 1), (p[0], p[1] + self.cfg.TAPE_W_CM * 0.5 * v.scale + 12), 10, (120, 114, 100), anchor="mt")
        n = rec.n
        for k in range(n):                              # goals / current targets
            tgt = snap["agents"][k][2]
            if tgt is not None:
                p = v.node_px(tgt)
                render.ring(s, AGV_COLORS[k], p, self.cfg.TAPE_W_CM * (0.72 + 0.08 * k) * v.scale, 2)
        if self.show_paths:
            for k in range(n):
                v.route(s, paths[k], AGV_COLORS[k], k, n)
        for k in range(n):
            f = rec.frames[k][i]
            if f.sonar is not None:
                v.sonar_cone(s, f)
        crashed = self.at_end and rec.status == "COLLISION"
        for k in range(n):
            f = rec.frames[k][i]
            jid = snap["agents"][k][7]
            carrying = jid is not None and jobs.get(jid, (0, ""))[1] == "CARRYING"
            v.agv(s, f, AGV_COLORS[k], k, carrying, rec.mode == "twin", crashed)
        s.set_clip(clip)

    def _status(self, i):
        if i == 0 and not self.playing:
            return "READY"
        return self.rec.status if self.at_end else "RUNNING"

    def _top(self, s, i, snap):
        pygame.draw.rect(s, PANEL, (0, 0, W, TOP))
        text(s, "AGV FLEET", (16, TOP // 2), 17, INK, bold=True, anchor="ml")
        text(s, "%d  %s   %dx%d   %d AGVs" % (self.preset_i + 1, self.sc.name.upper(), self.sc.rows, self.sc.cols, self.sc.n),
             (130, TOP // 2 + 1), 13, GOLD, bold=True, anchor="ml")
        x = 440
        for lab, on in (("GRID abstract", self.mode == "grid"), ("TWIN continuous", self.mode == "twin")):
            r = pygame.Rect(x, 9, 132, 28)
            pygame.draw.rect(s, BLUE if on else PANEL_HI, r, border_radius=14)
            text(s, lab, r.center, 13, INK if on else MUTED, bold=on, anchor="c")
            x += 138
        text(s, "simulation%s" % ("  ·  noise %d" % self.noise_k if self.mode == "twin" else ""), (x + 8, TOP // 2), 12, MUTED, anchor="ml")
        st = self._status(i)
        r = pygame.Rect(W - 190, 8, 174, 30)
        pygame.draw.rect(s, STATUS_COLOR.get(st, RED), r, border_radius=15)
        text(s, st.replace("_", " "), r.center, 15, (12, 14, 18), bold=True, anchor="c")
        text(s, "seed %d   F1 = help" % self.seed, (W - 204, TOP // 2), 13, MUTED, anchor="mr")

    def _panel(self, s, i, snap, beliefs, jobs):
        x0 = W - PANEL_W
        pygame.draw.rect(s, PANEL, (x0, TOP + 8, PANEL_W - 10, H - TOP - TL_H - 16), border_radius=12)
        x, y = x0 + 16, TOP + 20
        rec = self.rec
        f0 = rec.frames[0][i]

        def head(label):
            nonlocal y
            text(s, label, (x, y), 11, MUTED, bold=True)
            y += 17

        text(s, "%6.1f s" % f0.t, (x, y - 4), 30, INK, bold=True, mono=True)
        text(s, "/ %.0f s    step %d / %d" % (rec.duration, snap["step"], self.result["steps"]), (x + 150, y + 10), 13, MUTED, mono=True)
        y += 40
        used = snap.get("planner", "")
        text(s, "planner  %s" % fleet.PLANNER_LABEL[fleet.PLANNERS[self.planner_i]], (x, y), 13, INK)
        if used and used != fleet.PLANNERS[self.planner_i]:
            text(s, "now: %s" % used, (x + 250, y), 13, GOLD, bold=True)
        y += 18
        text(s, "belief   %s maps        allocation  %s" % (fleet.BELIEFS[self.belief_i], fleet_tasks.ALLOCATIONS[self.alloc_i]), (x, y), 13, INK)
        y += 26

        head("FLEET")
        done = sum(1 for j in jobs.values() if j[1] == "DONE")
        t = max(snap["time"], 1e-9)
        cells = [("jobs done", "%d/%d" % (done, len(jobs)) if jobs else "-"),
                 ("jobs / min", "%.2f" % (60.0 * done / t) if jobs and done else "-"),
                 ("conflicts", snap.get("conflicts", 0)), ("replans", snap.get("replans", 0)),
                 ("deadlocks", snap.get("deadlocks", 0) + snap.get("livelocks", 0)),
                 ("recovered", snap.get("recoveries", 0)), ("rescues", snap.get("rescues", 0)),
                 ("boxes found", snap.get("discovered", 0)), ("AGV on sonar", snap.get("robot_blocks", 0)),
                 ("sonar checks", sum(a[5] for a in snap["agents"]))]
        for k, (lab, val) in enumerate(cells):
            cx, cy = x + (k % 5) * 84, y + (k // 5) * 44
            hot = lab in ("deadlocks",) and val
            text(s, str(val), (cx, cy), 20, RED if hot else INK, bold=True, mono=True)
            text(s, lab, (cx, cy + 24), 11, MUTED)
        y += 96

        head("AGV      STATE     AT      TO     MOVES  WAITS  JOB")
        for k, a in enumerate(snap["agents"]):
            lab, node, tgt, moves, waits, _sonar, _rb, jid = a
            f = rec.frames[k][i]
            if f.state in ("FOLLOW", "CREEP", "TURN_BLIND", "TURN_SEARCH", "SONAR", "SETTLE"):
                lab = "MOVE" if f.state != "SONAR" else "SONAR"
            pygame.draw.rect(s, AGV_COLORS[k], (x, y + 1, 26, 16), border_radius=4)
            text(s, str(k + 1), (x + 13, y + 9), 12, (12, 14, 18), bold=True, anchor="c")
            text(s, lab, (x + 62, y), 13, LABEL_COLOR.get(lab, PURPLE), bold=True)
            row = "%d,%d   %s   %4d   %4d   %s" % (node[0], node[1], ("%d,%d" % tgt) if tgt else " - ", moves, waits,
                                                  ("#%d" % (jid + 1)) if jid is not None else "-")
            text(s, row, (x + 138, y), 13, INK, mono=True)
            y += 21
        y += 10

        head("RESERVATION TABLE   (node reserved by each AGV for the next steps)")
        steps = 8
        for q in range(steps):
            text(s, "t+%d" % q, (x + 40 + q * 46, y), 11, MUTED, mono=True)
        y += 15
        claims = {}
        for k, p in enumerate(snap["paths"]):
            for q in range(steps):
                claims.setdefault((p[min(q, len(p) - 1)], q), []).append(k)
        for k, p in enumerate(snap["paths"]):
            pygame.draw.rect(s, AGV_COLORS[k], (x, y + 2, 26, 13), border_radius=4)
            for q in range(steps):
                nd = p[min(q, len(p) - 1)]
                clash = len(claims[(nd, q)]) > 1
                moving = q < len(p) and (q == 0 or p[q] != p[q - 1])
                col = RED if clash else (INK if moving else MUTED)
                text(s, "%d,%d" % nd, (x + 40 + q * 46, y), 12, col, bold=clash, mono=True)
            y += 17
        y += 10

        if jobs:
            head("JOB QUEUE   (outline = assigned, filled = carrying, green = done)")
            for q, j in enumerate(snap["jobs"]):
                jid, state, agent, _p, _d = j
                r = pygame.Rect(x + (q % 16) * 25, y + (q // 16) * 25, 21, 21)
                if state in ("ASSIGNED", "CARRYING"):
                    pygame.draw.rect(s, AGV_COLORS[agent], r, 0 if state == "CARRYING" else 2, border_radius=5)
                else:
                    pygame.draw.rect(s, JOB_COLOR[state], r, 2 if state == "QUEUED" else 0, border_radius=5)
                text(s, str(jid + 1), r.center, 11, INK if state != "DONE" else (12, 14, 18), bold=True, anchor="c")
        else:
            head("BELIEF MAPS")
            if len(beliefs) == 1:
                text(s, "shared: %d node(s) known blocked" % len(beliefs[0]), (x, y), 13, INK)
            else:
                text(s, "private:  " + "  ".join("AGV%d: %d" % (k + 1, len(b)) for k, b in enumerate(beliefs)), (x, y), 13, INK)
            y += 20
            text(s, self.sc.note[:64], (x, y), 12, MUTED)

        mouse = pygame.mouse.get_pos()
        for b in self.buttons:
            b.draw(s, mouse)

    def _timeline(self, s, i):
        tl = self.tl_rect
        pygame.draw.rect(s, PANEL, (0, H - TL_H, W, TL_H))
        n = max(1, self.rec.nframes - 1)
        text(s, "TIMELINE", (tl.x, tl.y - 24), 11, MUTED, bold=True)
        lx = tl.x + 90
        for col, lab in ((BLUE, "replan"), (ORANGE, "obstacle found by sonar"), (RED, "deadlock / livelock -> recovery")):
            pygame.draw.rect(s, col, (lx, tl.y - 22, 10, 10), border_radius=2)
            lx = text(s, lab, (lx + 15, tl.y - 25), 11, MUTED).right + 16
        r = self.result
        summary = "result: %s   %d steps   %.0f s   collisions %d" % (r["status"], r["steps"], r["time_s"], r["collisions"])
        text(s, summary, (tl.right, tl.y - 25), 12, INK, anchor="tr")
        pygame.draw.rect(s, PANEL_HI, tl, border_radius=5)
        for fi in self.ticks:
            pygame.draw.line(s, (60, 68, 84), (tl.x + fi / n * tl.w, tl.y + 5), (tl.x + fi / n * tl.w, tl.bottom - 6), 1)
        for fi, kind in self.marks:
            xe = tl.x + fi / n * tl.w
            if kind == "plan":
                pygame.draw.line(s, BLUE, (xe, tl.y), (xe, tl.bottom - 1), 2)
            elif kind == "learn":
                pygame.draw.line(s, ORANGE, (xe + 2, tl.y), (xe + 2, tl.bottom - 1), 2)
            else:
                pygame.draw.polygon(s, RED, [(xe, tl.bottom + 2), (xe - 6, tl.bottom + 12), (xe + 6, tl.bottom + 12)])
        px = tl.x + int(i / n * tl.w)
        dim = pygame.Surface((tl.w, tl.h), pygame.SRCALPHA)
        dim.fill((10, 12, 16, 140), (px - tl.x, 0, tl.right - px, tl.h))
        s.blit(dim, tl)
        pygame.draw.line(s, INK, (px, tl.y - 5), (px, tl.bottom + 5), 2)
        pygame.draw.circle(s, INK, (px, tl.y - 6), 5)

    def _help(self, s):
        box = pygame.Rect(0, 0, 470, 36 + len(HELP) * 22)
        box.center = self.arena_rect.center
        sh = pygame.Surface(box.size, pygame.SRCALPHA)
        pygame.draw.rect(sh, (14, 16, 22, 238), sh.get_rect(), border_radius=14)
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

    def play_through(self, fps=30, hold=1.0, max_s=40.0):
        self.restart()
        t = 0.0
        while self.playing and t < max_s:
            self.frame(1.0 / fps)
            t += 1.0 / fps
        for _ in range(int(hold * fps)):
            self.frame(1.0 / fps)
        return t


def demo(app, path, fps=30):
    """A scripted tour of the fleet features, recorded to .mp4 or .gif."""
    app.cap.start("gif" if path.endswith(".gif") else "mp4", path, fps)

    def scene(preset, planner, mode, n, speed, msg, belief=0, max_s=40.0):
        app.preset_i, app.planner_i, app.mode, app.n_agents = preset, planner, mode, n
        app.belief_i, app.speed_i = belief, speed
        app.rebuild()
        app.say(msg, 6.0)
        app.play_through(fps, max_s=max_s)

    scene(0, 1, "twin", 2, 2, "HEAD-ON on digital twins, CBS: one AGV steps aside, an unknown box is found by sonar")
    scene(3, 2, "grid", 2, 2, "CORRIDOR, no coordination: deadlock is detected, then recovered by coordinated replanning")
    scene(1, 1, "twin", 4, 2, "CROSSING, CBS, 4 digital twins: nobody enters a node that was not empty one step before")
    scene(4, 0, "grid", 3, 2, "BLOCKED GOAL: the parked AGV 2 makes room for AGV 1", belief=1)
    scene(5, 0, "grid", 4, 5, "SMALL WAREHOUSE, 4 AGVs, Hungarian allocation: heatmap = reserved steps per node")
    scene(5, 0, "twin", 6, 5, "SMALL WAREHOUSE, 6 digital twins: pickup (P) -> drop-off (D), then back home", max_s=45.0)
    return app.cap.stop()


def selftest(check):
    """Headless UI test, called by test_fleet.py."""
    import tempfile
    app = App(headless=True)
    ok = True
    for k, (name, _f) in enumerate(fleet_tasks.PRESETS):
        app.set_preset(k)
        for frac in (0.0, 0.37, 1.0):
            app.playhead = frac * (app.rec.nframes - 1)
            app.frame(0.0)
        ok &= app.result["status"] == "OK" and app.result["collisions"] == 0
        ok &= all(len(f) == app.rec.nframes for f in app.rec.frames)
    check("UI: all 6 presets simulate, draw at start / middle / end, equal frame counts", ok)
    app.set_preset(1)
    for attr, cnt in (("planner_i", 3), ("belief_i", 2), ("alloc_i", 2)):
        for _ in range(cnt):
            app.cycle(attr, cnt, lambda: "x")
            app.playhead = 0.5 * (app.rec.nframes - 1)
            app.frame(0.0)
    app.set_mode("twin")
    app.play_through(fps=10, hold=0.2, max_s=5.0)
    check("UI: planner / belief / allocation switches and twin mode render", app.rec.mode == "twin" and app.result["status"] == "OK")
    app.step(-1)
    a = app.frame_i
    app.step(1)
    check("UI: stepping moves between fleet steps", app.frame_i > a)
    app.show_help = True
    app.frame(0.0)
    path = os.path.join(tempfile.mkdtemp(), "fleet_shot.png")
    app.cap.shot(app.screen, path)
    img = pygame.image.load(path)
    cols = {tuple(img.get_at((x, y)))[:3] for x in range(20, 900, 23) for y in range(60, 760, 29)}
    check("UI: screenshot written and not blank", os.path.getsize(path) > 20000 and len(cols) > 12, "%d colours sampled" % len(cols))
    pygame.quit()


def main(argv=None):
    ap = argparse.ArgumentParser(description="AGV fleet simulator UI")
    ap.add_argument("--demo", metavar="FILE", help="record the scripted demo to .mp4 or .gif and exit")
    ap.add_argument("--shot", metavar="FILE", help="save one screenshot and exit")
    ap.add_argument("--frac", type=float, default=0.45, help="where in the run --shot is taken (0..1)")
    ap.add_argument("--preset", default="small warehouse", choices=[n for n, _ in fleet_tasks.PRESETS])
    ap.add_argument("--planner", default="prioritized", choices=fleet.PLANNERS)
    ap.add_argument("--belief", default="shared", choices=fleet.BELIEFS)
    ap.add_argument("--allocation", default="hungarian", choices=fleet_tasks.ALLOCATIONS)
    ap.add_argument("--mode", default="grid", choices=("grid", "twin"))
    ap.add_argument("--n", type=int, default=4, help="number of AGVs (2..6)")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)
    headless = bool(a.demo or a.shot)
    if headless and not os.environ.get("DISPLAY") and sys.platform.startswith("linux"):
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    app = App(headless)
    app.preset_i = [n for n, _ in fleet_tasks.PRESETS].index(a.preset)
    app.planner_i, app.belief_i = fleet.PLANNERS.index(a.planner), fleet.BELIEFS.index(a.belief)
    app.alloc_i, app.mode = fleet_tasks.ALLOCATIONS.index(a.allocation), a.mode
    app.n_agents, app.seed = max(2, min(6, a.n)), a.seed
    app.rebuild()
    if a.demo:
        print("demo saved:", demo(app, a.demo))
    elif a.shot:
        app.playhead = a.frac * (app.rec.nframes - 1)
        app.frame(0.0)
        print("screenshot saved:", app.cap.shot(app.screen, a.shot))
    else:
        app.run()


if __name__ == "__main__":
    main()
