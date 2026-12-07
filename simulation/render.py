# render.py -- pygame drawing of the tape grid, obstacles, overlays and robot.
# Works for any ROWS x COLS; every size comes from agv_config.Config (cm).

import math

import pygame
from pygame import gfxdraw

import agv_config  # noqa: F401
import grid_nav

# palette -------------------------------------------------------------------
BG = (17, 20, 26)
PANEL = (27, 31, 40)
PANEL_HI = (38, 44, 56)
INK = (228, 232, 240)
MUTED = (138, 148, 166)
FLOOR = (233, 229, 219)
FLOOR_DOT = (212, 207, 195)
TAPE = (26, 26, 29)
BLUE = (66, 135, 245)
ORANGE = (245, 150, 50)
GREEN = (52, 199, 110)
RED = (232, 72, 72)
PURPLE = (160, 120, 245)
TEAL = (40, 190, 190)
GOLD = (240, 196, 60)
CARD = (196, 146, 86)
CARD_DARK = (140, 98, 52)

STATE_COLOR = {
    'IDLE': (80, 88, 104), 'FOLLOW': BLUE, 'CREEP': TEAL, 'SETTLE': (110, 120, 138),
    'TURN_BLIND': ORANGE, 'TURN_SEARCH': GOLD, 'SONAR': PURPLE, 'FAULT': RED,
    'CRASH': RED, 'LOST': RED, 'WRONG_NODE': RED, 'FALSE_NO_PATH': RED,
}

_fonts = {}
_texts = {}


def font(size, bold=False, mono=False):
    key = (size, bold, mono)
    if key not in _fonts:
        names = "consolas,dejavusansmono,menlo,couriernew" if mono else "segoeui,inter,dejavusans,helveticaneue,arial"
        _fonts[key] = pygame.font.SysFont(names, size, bold=bold)
    return _fonts[key]


def text(surf, s, pos, size=14, color=INK, bold=False, mono=False, anchor="tl"):
    key = (s, size, color, bold, mono)
    img = _texts.get(key)
    if img is None:
        if len(_texts) > 3000:
            _texts.clear()
        img = _texts[key] = font(size, bold, mono).render(s, True, color)
    r = img.get_rect()
    setattr(r, {"tl": "topleft", "c": "center", "tr": "topright", "ml": "midleft",
                "mr": "midright", "mt": "midtop"}[anchor], (int(pos[0]), int(pos[1])))
    surf.blit(img, r)
    return r


def poly(surf, color, pts):
    pts = [(int(round(x)), int(round(y))) for x, y in pts]
    gfxdraw.filled_polygon(surf, pts, color)
    gfxdraw.aapolygon(surf, pts, color)


def disc(surf, color, pos, r):
    x, y, r = int(round(pos[0])), int(round(pos[1])), max(1, int(round(r)))
    gfxdraw.filled_circle(surf, x, y, r, color)
    gfxdraw.aacircle(surf, x, y, r, color)


def ring(surf, color, pos, r, width=2):
    for k in range(width):
        gfxdraw.aacircle(surf, int(round(pos[0])), int(round(pos[1])), max(1, int(round(r)) - k), color)


def dashed(surf, color, a, b, dash=9, gap=6, width=3):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    if n < 1:
        return
    ux, uy = dx / n, dy / n
    d = 0.0
    while d < n:
        e = min(n, d + dash)
        pygame.draw.line(surf, color, (a[0] + ux * d, a[1] + uy * d), (a[0] + ux * e, a[1] + uy * e), width)
        d += dash + gap


class ArenaView:
    """World (cm) <-> screen (px) mapping plus all arena drawing."""

    MARGIN_CM = 19.0

    def __init__(self, rect, cfg, rows, cols):
        self.rect = pygame.Rect(rect)
        self.cfg = cfg
        self.rows = rows
        self.cols = cols
        s = cfg.NODE_SPACING_CM
        w_cm = (cols - 1) * s + 2 * self.MARGIN_CM
        h_cm = (rows - 1) * s + 2 * self.MARGIN_CM
        self.scale = min(self.rect.w / w_cm, self.rect.h / h_cm)
        self.ox = self.rect.centerx - (cols - 1) * s * self.scale / 2
        self.oy = self.rect.centery - (rows - 1) * s * self.scale / 2
        self._bg = None
        self._trail = (None, [])

    def px(self, x, y):
        return self.ox + x * self.scale, self.oy + y * self.scale

    def cm(self, px, py):
        return (px - self.ox) / self.scale, (py - self.oy) / self.scale

    def node_px(self, node):
        s = self.cfg.NODE_SPACING_CM
        return self.px(node[1] * s, node[0] * s)

    def node_at(self, pos):
        """Node under the mouse, or None."""
        s = self.cfg.NODE_SPACING_CM
        x, y = self.cm(*pos)
        n = (int(round(y / s)), int(round(x / s)))
        if 0 <= n[0] < self.rows and 0 <= n[1] < self.cols and \
                math.hypot(x - n[1] * s, y - n[0] * s) < 0.42 * s:
            return n
        return None

    # ------------------------------------------------------------ static layer
    def background(self):
        if self._bg is not None:
            return self._bg
        c, k = self.cfg, self.scale
        s = c.NODE_SPACING_CM
        bg = pygame.Surface(self.rect.size)
        bg.fill(BG)
        off = (-self.rect.x, -self.rect.y)
        m = self.MARGIN_CM - 3
        x0, y0 = self.px(-m, -m)
        x1, y1 = self.px((self.cols - 1) * s + m, (self.rows - 1) * s + m)
        floor = pygame.Rect(x0 + off[0], y0 + off[1], x1 - x0, y1 - y0)
        pygame.draw.rect(bg, FLOOR, floor, border_radius=14)
        step = 5.0                                     # 5 cm dot grid = scale reference
        gx = -m + (m % step)
        while gx <= (self.cols - 1) * s + m:
            gy = -m + (m % step)
            while gy <= (self.rows - 1) * s + m:
                p = self.px(gx, gy)
                bg.set_at((int(p[0] + off[0]), int(p[1] + off[1])), FLOOR_DOT)
                gy += step
            gx += step
        hw, ov = c.TAPE_W_CM / 2, c.TAPE_OVERHANG_CM
        for r in range(self.rows):
            a = self.px(-ov, r * s - hw)
            b = self.px((self.cols - 1) * s + ov, r * s + hw)
            pygame.draw.rect(bg, TAPE, (a[0] + off[0], a[1] + off[1], b[0] - a[0], b[1] - a[1]))
        for q in range(self.cols):
            a = self.px(q * s - hw, -ov)
            b = self.px(q * s + hw, (self.rows - 1) * s + ov)
            pygame.draw.rect(bg, TAPE, (a[0] + off[0], a[1] + off[1], b[0] - a[0], b[1] - a[1]))
        fs = max(10, min(15, int(k * 2.3)))
        for r in range(self.rows):
            for q in range(self.cols):
                p = self.px(q * s + hw + 1.2, r * s + hw + 0.8)
                text(bg, "%d,%d" % (r, q), (p[0] + off[0], p[1] + off[1]), fs, (150, 144, 130), mono=True)
        # 10 cm scale bar
        a = self.px(-m + 2, (self.rows - 1) * s + m - 2.2)
        pygame.draw.line(bg, (120, 114, 100), (a[0] + off[0], a[1] + off[1]), (a[0] + off[0] + 10 * k, a[1] + off[1]), 2)
        text(bg, "10 cm", (a[0] + off[0] + 10 * k + 6, a[1] + off[1]), 11, (120, 114, 100), anchor="ml")
        self._bg = bg
        return bg

    # ------------------------------------------------------------ pieces
    def marker(self, surf, node, color, label):
        p = self.node_px(node)
        r = self.cfg.TAPE_W_CM * 0.95 * self.scale
        ring(surf, color, p, r, 3)
        tag = pygame.Rect(0, 0, 18, 18)
        tag.center = (p[0] - r * 0.95, p[1] - r * 0.95)
        pygame.draw.rect(surf, color, tag, border_radius=5)
        text(surf, label, tag.center, 13, (15, 18, 24), bold=True, anchor="c")

    def obstacle(self, surf, node, hidden):
        c, k = self.cfg, self.scale
        cx, cy = self.node_px(node)
        h = c.OBSTACLE_CM / 2 * k
        box = pygame.Rect(cx - h, cy - h, 2 * h, 2 * h)
        if hidden:                                     # true but not yet discovered
            ghost = pygame.Surface(box.size, pygame.SRCALPHA)
            ghost.fill((*CARD, 120))
            surf.blit(ghost, box)
            for i in range(4):
                a = (box.topleft, box.topright, box.bottomright, box.bottomleft)[i]
                b = (box.topright, box.bottomright, box.bottomleft, box.topleft)[i]
                dashed(surf, CARD_DARK, a, b, 5, 4, 2)
            text(surf, "?", box.center, max(12, int(h)), (90, 60, 30), bold=True, anchor="c")
            return
        sh = pygame.Surface((box.w + 10, box.h + 10), pygame.SRCALPHA)
        pygame.draw.rect(sh, (0, 0, 0, 70), (0, 0, box.w + 4, box.h + 4), border_radius=4)
        surf.blit(sh, (box.x + 3, box.y + 4))
        pygame.draw.rect(surf, CARD, box, border_radius=3)
        pygame.draw.rect(surf, CARD_DARK, box, 2, border_radius=3)
        pygame.draw.line(surf, (222, 190, 140), (box.centerx, box.y + 2), (box.centerx, box.bottom - 3), max(2, int(h * 0.22)))

    def belief_mark(self, surf, node):
        p = self.node_px(node)
        r = self.cfg.OBSTACLE_CM * 0.82 * self.scale
        ring(surf, RED, p, r, 3)
        d = r * 0.42
        for sx in (-1, 1):
            pygame.draw.line(surf, RED, (p[0] - d * sx, p[1] - d), (p[0] + d * sx, p[1] + d), 3)

    def plan(self, surf, path):
        pts = [self.node_px(n) for n in path]
        for a, b in zip(pts, pts[1:]):
            dashed(surf, (0, 160, 215), a, b, 10, 7, 3)
        for p in pts[1:]:
            disc(surf, (0, 160, 215), p, 4)

    def trail(self, surf, rec, i):
        key, pts = self._trail
        if key is not rec:
            pts = [self.px(f.x, f.y) for f in rec.frames]
            self._trail = (rec, pts)
        if i >= 2:
            pygame.draw.lines(surf, (255, 140, 40), False, pts[:i + 1:2] + [pts[i]], 3)

    def sonar_cone(self, surf, f):
        c, k = self.cfg, self.scale
        d, blocked = f.sonar
        show = min(d, 46.0) if d < 900 else 46.0
        ox = f.x + c.SONAR_AHEAD_CM * math.cos(f.th)
        oy = f.y + c.SONAR_AHEAD_CM * math.sin(f.th)
        half = math.radians(c.SONAR_HALF_ANGLE_DEG)
        pts = [self.px(ox, oy)]
        for j in range(13):
            a = f.th - half + 2 * half * j / 12
            pts.append(self.px(ox + show * math.cos(a), oy + show * math.sin(a)))
        col = RED if blocked else (60, 190, 235)
        poly(surf, (*col, 70), pts)
        pygame.draw.aalines(surf, col, False, pts[1:])
        # threshold arc
        thr = [self.px(ox + c.SONAR_BLOCK_CM * math.cos(f.th - half + 2 * half * j / 12),
                       oy + c.SONAR_BLOCK_CM * math.sin(f.th - half + 2 * half * j / 12)) for j in range(13)]
        for a, b in zip(thr[::2], thr[1::2]):
            pygame.draw.line(surf, (*col,), a, b, 1)
        lab = "%.1f cm" % d if d < 900 else "no echo"
        tip = self.px(ox + (show + 4) * math.cos(f.th), oy + (show + 4) * math.sin(f.th))
        r = text(surf, lab, tip, 13, (255, 255, 255), bold=True, anchor="c")
        pygame.draw.rect(surf, col, r.inflate(10, 4), border_radius=5)
        text(surf, lab, tip, 13, (15, 18, 24), bold=True, anchor="c")

    def robot(self, surf, f, detailed=True, crashed=False):
        c, k = self.cfg, self.scale
        fx, fy = math.cos(f.th), math.sin(f.th)
        rx, ry = -fy, fx

        def P(a, b):                                   # robot frame (ahead, right) -> px
            return self.px(f.x + a * fx + b * rx, f.y + a * fy + b * ry)

        hw = c.BODY_W_CM / 2
        body = [P(c.FRONT_CM, -hw), P(c.FRONT_CM, hw), P(-c.REAR_CM, hw), P(-c.REAR_CM, -hw)]
        shadow = [(x + 3, y + 4) for x, y in body]
        poly(surf, (0, 0, 0, 55), shadow)
        tw, wr = c.TRACK_CM / 2, c.WHEEL_D_CM / 2
        for side in (-1, 1):                           # drive wheels at the axle
            y0 = side * tw
            poly(surf, (22, 22, 26), [P(wr, y0 - c.WHEEL_W_CM / 2), P(wr, y0 + c.WHEEL_W_CM / 2),
                                      P(-wr, y0 + c.WHEEL_W_CM / 2), P(-wr, y0 - c.WHEEL_W_CM / 2)])
        base = (214, 70, 70) if crashed else (42, 108, 214)
        poly(surf, (*base, 205), body)
        pygame.draw.aalines(surf, (200, 222, 255), True, body)
        disc(surf, (150, 160, 176), P(-c.REAR_CM + 2.2, 0), 0.9 * k)          # caster
        span = (c.IR_COUNT - 1) * c.IR_PITCH_CM / 2 + 1.1
        poly(surf, (16, 18, 22), [P(c.SENSOR_AHEAD_CM + 0.75, -span), P(c.SENSOR_AHEAD_CM + 0.75, span),
                                  P(c.SENSOR_AHEAD_CM - 0.75, span), P(c.SENSOR_AHEAD_CM - 0.75, -span)])
        if detailed and f.bits is not None:
            mid = (c.IR_COUNT - 1) / 2
            for i, on in enumerate(f.bits):
                p = P(c.SENSOR_AHEAD_CM, (i - mid) * c.IR_PITCH_CM)
                if on:
                    disc(surf, (60, 255, 130, 70), p, 0.95 * k)
                    disc(surf, (90, 255, 150), p, 0.5 * k)
                else:
                    disc(surf, (92, 100, 116), p, 0.42 * k)
        for side in (-1, 1):                           # HC-SR04 "eyes"
            p = P(c.SONAR_AHEAD_CM - 2.0, side * 1.3)
            disc(surf, (205, 212, 224), p, 0.85 * k)
            disc(surf, (60, 66, 78), p, 0.5 * k)
        # axle cross + heading arrow
        a = P(0, 0)
        pygame.draw.line(surf, (255, 255, 255), (a[0] - 4, a[1]), (a[0] + 4, a[1]), 1)
        pygame.draw.line(surf, (255, 255, 255), (a[0], a[1] - 4), (a[0], a[1] + 4), 1)
        poly(surf, (255, 255, 255, 190), [P(3.4, 0), P(0.6, -1.7), P(0.6, 1.7)])
        poly(surf, (255, 255, 255, 190), [P(0.8, -0.5), P(0.8, 0.5), P(-4.5, 0.5), P(-4.5, -0.5)])

    # ------------------------------------------------------------ whole arena
    def plan_overlay(self, surf, plan):
        """Expanded nodes as tiles shaded by g (one hue, light = small), frontier
        as orange outlines, g value printed when the tile is big enough."""
        g = plan["g"]
        half = self.cfg.NODE_SPACING_CM * 0.27 * self.scale
        vals = [g[n] for n in plan["expanded"] if n in g]
        lo, hi = (min(vals), max(vals)) if vals else (0.0, 1.0)
        layer = pygame.Surface(self.rect.size, pygame.SRCALPHA)
        ox, oy = self.rect.topleft
        for n in plan["expanded"]:
            u = (g.get(n, lo) - lo) / (hi - lo) if hi > lo else 0.0
            col = (int(190 - 150 * u), int(215 - 125 * u), int(250 - 60 * u), 185)
            p = self.node_px(n)
            pygame.draw.rect(layer, col, (p[0] - half - ox, p[1] - half - oy, 2 * half, 2 * half), border_radius=5)
        for n in plan["frontier"]:
            p = self.node_px(n)
            pygame.draw.rect(layer, (245, 150, 50, 235), (p[0] - half - ox, p[1] - half - oy, 2 * half, 2 * half), 3, border_radius=5)
        surf.blit(layer, self.rect)
        if half >= 15:
            fs = 11 if half < 22 else 13
            for n in set(plan["expanded"]) | set(plan["frontier"]):
                if n in g:
                    v = g[n]
                    p = self.node_px(n)
                    lab = "%d" % v if float(v).is_integer() else "%.1f" % v
                    col = (255, 255, 255) if n in plan["expanded"] else (150, 84, 10)
                    text(surf, lab, (p[0] - half + 4, p[1] - half + 2), fs, col, bold=True, mono=True)
        lab = "%s: %d expanded, %d on the frontier, numbers = %s" % (
            plan["name"], len(plan["expanded"]), len(plan["frontier"]), plan["meaning"])
        box = text(surf, lab, (self.rect.centerx, self.rect.bottom - 13), 12, (225, 230, 240), anchor="c")
        pygame.draw.rect(surf, (20, 24, 32), box.inflate(18, 8), border_radius=8)
        text(surf, lab, (self.rect.centerx, self.rect.bottom - 13), 12, (225, 230, 240), anchor="c")

    def draw(self, surf, rec, i, show_true=True, show_belief=True, hover=None, show_plan=False):
        surf.blit(self.background(), self.rect)
        clip = surf.get_clip()
        surf.set_clip(self.rect)
        f = rec.frames[i]
        belief = rec.belief_at(i)
        plan = rec.plan_at(i) if show_plan else None
        if plan:
            self.plan_overlay(surf, plan)
        if show_belief and f.node is not None and f.node != rec.goal:
            path = grid_nav.bfs(f.node, rec.goal, belief, f.heading)
            if path:
                self.plan(surf, path)
        self.trail(surf, rec, i)
        self.marker(surf, rec.start, GREEN, "S")
        self.marker(surf, rec.goal, GOLD, "G")
        for n in sorted(rec.obstacles_at(i)):
            known = n in belief
            if show_true or known:
                self.obstacle(surf, n, hidden=not known)
        if show_belief:
            for n in belief:
                self.belief_mark(surf, n)
        if hover is not None:
            ring(surf, (255, 255, 255), self.node_px(hover), self.cfg.TAPE_W_CM * 1.25 * self.scale, 2)
        if f.sonar is not None:
            self.sonar_cone(surf, f)
        self.robot(surf, f, detailed=rec.mode == "twin",
                   crashed=rec.outcome == "CRASH" and i >= len(rec.frames) - 26)
        surf.set_clip(clip)
