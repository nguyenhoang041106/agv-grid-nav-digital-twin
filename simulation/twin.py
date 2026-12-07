# twin.py -- continuous 2D digital twin of the ESP32 AGV (headless, no pygame).
#
#   Arena        tape grid + obstacle boxes, in cm (x east, y south, node (r,c) at
#                x = c*30, y = r*30)
#   Twin         the robot: differential-drive physics, motor model fitted to the
#                v3.3 calibration, 5 IR sensors, HC-SR04 beam cone, failure
#                injection. It implements the HAL that node_layer.NodeLayer needs.
#   run_mission  Arena + Twin + NodeLayer + grid_nav.navigate() -> Recording
#
# grid_nav.py is used unchanged; ROWS/COLS are set at run time (module
# attributes), never by editing the file.

import math
import random

from agv_config import DEFAULT, Noise
import grid_nav
from node_layer import NodeLayer, NodeFault
from recording import Recording, Frame, heading_angle, judge


class TwinCrash(Exception):
    """The robot body touched an obstacle box."""


# ---------------------------------------------------------------------------
class Arena:
    def __init__(self, cfg, rows, cols, obstacles=()):
        self.cfg = cfg
        self.rows = rows
        self.cols = cols
        s = cfg.NODE_SPACING_CM
        self.w = (cols - 1) * s           # x of the last column
        self.h = (rows - 1) * s           # y of the last row
        self.set_obstacles(obstacles)

    def set_obstacles(self, obstacles):
        """(Re)place the obstacle boxes -- called again when the world is dynamic."""
        self.obstacles = set(obstacles)
        half = self.cfg.OBSTACLE_CM / 2.0
        self.boxes = []                   # (xmin, ymin, xmax, ymax)
        for n in self.obstacles:
            x, y = self.node_xy(n)
            self.boxes.append((x - half, y - half, x + half, y + half))

    def node_xy(self, node):
        s = self.cfg.NODE_SPACING_CM
        return node[1] * s, node[0] * s

    def nearest_node(self, x, y):
        s = self.cfg.NODE_SPACING_CM
        return (int(round(y / s)), int(round(x / s)))

    def on_tape(self, x, y):
        """Is the floor black at (x, y)?  O(1): check nearest row and column."""
        c = self.cfg
        s = c.NODE_SPACING_CM
        hw = c.TAPE_W_CM / 2.0
        ov = c.TAPE_OVERHANG_CM
        r = round(y / s)
        if 0 <= r < self.rows and abs(y - r * s) <= hw and -ov <= x <= self.w + ov:
            return True
        k = round(x / s)
        if 0 <= k < self.cols and abs(x - k * s) <= hw and -ov <= y <= self.h + ov:
            return True
        return False

    def ray_hit(self, ox, oy, dx, dy):
        """Distance along a ray to the nearest obstacle box (inf if none)."""
        best = math.inf
        for (x0, y0, x1, y1) in self.boxes:
            tmin, tmax = 0.0, math.inf
            ok = True
            for o, d, lo, hi in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
                if abs(d) < 1e-12:
                    if o < lo or o > hi:
                        ok = False
                        break
                else:
                    t1, t2 = (lo - o) / d, (hi - o) / d
                    if t1 > t2:
                        t1, t2 = t2, t1
                    tmin, tmax = max(tmin, t1), min(tmax, t2)
                    if tmin > tmax:
                        ok = False
                        break
            if ok and tmin < best:
                best = tmin
        return best


def _rect_hits_box(corners, box):
    """Separating-axis test: rotated rectangle (4 corners) vs axis-aligned box."""
    x0, y0, x1, y1 = box
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    if max(xs) < x0 or min(xs) > x1 or max(ys) < y0 or min(ys) > y1:
        return False
    bc = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    for i in range(2):                    # the two edge directions of the body
        ax = corners[i + 1][0] - corners[i][0]
        ay = corners[i + 1][1] - corners[i][1]
        a = [p[0] * ax + p[1] * ay for p in corners]
        b = [p[0] * ax + p[1] * ay for p in bc]
        if max(a) < min(b) or max(b) < min(a):
            return False
    return True


# ---------------------------------------------------------------------------
class Twin:
    """The simulated robot. Pose = axle midpoint (x, y) and heading th (rad)."""

    def __init__(self, cfg, arena, node, heading, noise=None, seed=0, record=None):
        self.cfg = cfg
        self.arena = arena
        self.noise = noise or Noise()
        self.rng = random.Random(seed)
        self.x, self.y = arena.node_xy(node)
        self.th = heading_angle(heading)
        self.vl = self.vr = 0.0           # real wheel speeds, cm/s
        self.duty_l = self.duty_r = 0     # signed PWM after _shape/scale/cap
        self.t_ms = 0
        self.odo = 0.0
        self.rec = record                 # Recording or None (fast Monte Carlo)
        self.layer = None                 # set by run_mission (for believed pose)
        self.state = 'IDLE'
        self.bits = (False,) * cfg.IR_COUNT
        self.sonar_vis = None
        n = self.noise
        imb = self.rng.gauss(0.0, n.wheel_imbalance) if n.wheel_imbalance else 0.0
        self.gain_l = 1.0 - imb / 2.0     # fixed for the whole mission
        self.gain_r = 1.0 + imb / 2.0
        self.spin_gain = 1.0              # redrawn at the start of every spin
        self._spinning = False
        self._alpha = 1.0 - math.exp(-(cfg.LOOP_MS / 1000.0 / cfg.PHYS_SUBSTEPS) / cfg.MOTOR_TAU_S)
        self.read_ir()
        self._record()

    # ------------------------------------------------------------ geometry
    def ir_points(self):
        c = self.cfg
        fx, fy = math.cos(self.th), math.sin(self.th)
        rx, ry = -fy, fx                  # robot's right-hand side
        bx, by = self.x + c.SENSOR_AHEAD_CM * fx, self.y + c.SENSOR_AHEAD_CM * fy
        mid = (c.IR_COUNT - 1) / 2.0
        return [(bx + (i - mid) * c.IR_PITCH_CM * rx, by + (i - mid) * c.IR_PITCH_CM * ry)
                for i in range(c.IR_COUNT)]

    def body_corners(self):
        c = self.cfg
        fx, fy = math.cos(self.th), math.sin(self.th)
        rx, ry = -fy, fx
        hw = c.BODY_W_CM / 2.0
        out = []
        for a, b in ((c.FRONT_CM, -hw), (c.FRONT_CM, hw), (-c.REAR_CM, hw), (-c.REAR_CM, -hw)):
            out.append((self.x + a * fx + b * rx, self.y + a * fy + b * ry))
        return out

    # ------------------------------------------------------------ HAL: sensors
    def read_ir(self):
        p = self.noise.ir_flip
        bits = []
        for (x, y) in self.ir_points():
            on = self.arena.on_tape(x, y)
            if p and self.rng.random() < p:
                on = not on
            bits.append(on)
        self.bits = tuple(bits)
        return bits

    def true_range(self):
        """Noise-free sonar range: nearest box inside the beam cone."""
        c = self.cfg
        ox = self.x + c.SONAR_AHEAD_CM * math.cos(self.th)
        oy = self.y + c.SONAR_AHEAD_CM * math.sin(self.th)
        half = math.radians(c.SONAR_HALF_ANGLE_DEG)
        best = math.inf
        for i in range(c.SONAR_RAYS):
            a = self.th - half + 2 * half * i / (c.SONAR_RAYS - 1)
            best = min(best, self.arena.ray_hit(ox, oy, math.cos(a), math.sin(a)))
        return best

    def ping_cm(self):
        c, n, rng = self.cfg, self.noise, self.rng
        d = self.true_range()
        max_cm = min(c.SONAR_MAX_CM, c.US_TIMEOUT_US * 0.0343 / 2.0)
        if n.sonar_miss and rng.random() < n.sonar_miss:
            d = 999.0
        elif n.sonar_false_pos and rng.random() < n.sonar_false_pos:
            d = rng.uniform(*c.SONAR_PHANTOM_CM)
        elif d != math.inf and n.sonar_sigma_cm:
            d += rng.gauss(0.0, n.sonar_sigma_cm)
        if d < c.SONAR_MIN_CM or d > max_cm:
            d = 999.0
        self.sonar_vis = (d, d <= c.SONAR_BLOCK_CM)
        return d

    # ------------------------------------------------------------ HAL: motors
    def _duty(self, v, scale):
        c = self.cfg
        v = int(v)
        if 0 < v < c.MIN_RUN_PWM:         # _shape(): dead-band of v3.3
            v = c.MIN_RUN_PWM
        elif -c.MIN_RUN_PWM < v < 0:
            v = -c.MIN_RUN_PWM
        d = min(int(abs(v) * scale + 0.5), c.MAX_PWM)
        return d if v > 0 else -d

    def drive(self, left, right):
        self.duty_l = self._duty(left, self.cfg.L_SCALE)
        self.duty_r = self._duty(right, self.cfg.R_SCALE)
        spinning = self.duty_l * self.duty_r < 0
        if spinning and not self._spinning:
            e = self.noise.turn_error
            self.spin_gain = 1.0 + (self.rng.gauss(0.0, e) if e else 0.0)
        self._spinning = spinning

    def stop(self):
        self.duty_l = self.duty_r = 0
        self._spinning = False

    # ------------------------------------------------------------ HAL: time
    def now_ms(self):
        return self.t_ms

    def since(self, t0):
        return self.t_ms - t0

    def wait_ms(self, ms):
        for _ in range(max(1, int(round(ms / self.cfg.LOOP_MS)))):
            self._tick()

    # ------------------------------------------------------------ physics
    def _target(self, duty, scale, gain):
        # R_SCALE exists because that motor is weaker, so the model divides it
        # back out: with the firmware scales the two wheels are balanced.
        v = self.cfg.wheel_speed(abs(duty) / scale) * gain
        if self._spinning:
            v *= self.spin_gain
        slip = self.noise.wheel_slip
        if slip:
            v *= 1.0 + self.rng.gauss(0.0, slip)
        return v if duty > 0 else -v

    def _tick(self):
        """Advance one 10 ms control period."""
        c = self.cfg
        tl = self._target(self.duty_l, c.L_SCALE, self.gain_l) if self.duty_l else 0.0
        tr = self._target(self.duty_r, c.R_SCALE, self.gain_r) if self.duty_r else 0.0
        dt = c.LOOP_MS / 1000.0 / c.PHYS_SUBSTEPS
        for _ in range(c.PHYS_SUBSTEPS):
            self.vl += (tl - self.vl) * self._alpha
            self.vr += (tr - self.vr) * self._alpha
            v = (self.vl + self.vr) / 2.0
            w = (self.vl - self.vr) / c.TRACK_CM      # + = clockwise = right turn
            self.x += v * math.cos(self.th) * dt
            self.y += v * math.sin(self.th) * dt
            self.th += w * dt
            self.odo += abs(v) * dt
        self.t_ms += c.LOOP_MS
        if self.state != 'SONAR':
            self.sonar_vis = None
        if self.rec is not None:
            if self.state not in ('FOLLOW', 'TURN_SEARCH'):
                # nobody is reading the bar now: show the true floor under it
                # (no random numbers used, so recording never changes a run)
                self.bits = tuple(self.arena.on_tape(x, y) for (x, y) in self.ir_points())
            self._record()
        if self.arena.boxes:
            corners = self.body_corners()
            for box in self.arena.boxes:
                if _rect_hits_box(corners, box):
                    self.stop()
                    raise TwinCrash()

    def _record(self):
        if self.rec is None:
            return
        lay = self.layer
        self.rec.frames.append(Frame(
            self.t_ms / 1000.0, self.x, self.y, self.th, self.bits,
            self.duty_l, self.duty_r, self.state, self.sonar_vis,
            lay.node if lay else None, lay.heading if lay else None, self.odo))

    def at_node(self, node):
        nx, ny = self.arena.node_xy(node)
        return math.hypot(self.x - nx, self.y - ny) <= self.cfg.NODE_TOL_CM


# ---------------------------------------------------------------------------
def run_mission(obstacles, start=(0, 0), heading=grid_nav.S, goal=None,
                rows=None, cols=None, cfg=DEFAULT, noise=None, seed=0, record=True,
                navigator=None, dynamics=None):
    """Fly one whole mission on the twin. Returns a Recording (frames only if
    record=True). rec.outcome / rec.success compare against the ground truth.

    navigator  None = the unchanged grid_nav.navigate. Otherwise a factory
               f(clock, on_plan, on_belief, on_phase) that returns
               nav(node, heading, goal, do, blocked_ahead) -> (status, node, heading)
               (see missions.make_navigator).
    dynamics   None = static world, or a worlds.Dynamics; it is stepped after
               every finished 'F' and after every BLOCKED sonar check."""
    rows = rows or grid_nav.ROWS
    cols = cols or grid_nav.COLS
    if goal is None:
        goal = (rows - 1, cols - 1)
    old = grid_nav.ROWS, grid_nav.COLS
    grid_nav.ROWS, grid_nav.COLS = rows, cols
    try:
        if not grid_nav.in_grid(start) or not grid_nav.in_grid(goal):
            raise ValueError("start and goal must be on the grid")
        if start in obstacles:
            raise ValueError("start node may not be an obstacle")
        rec = Recording("twin", rows, cols, cfg.NODE_SPACING_CM, obstacles, start, heading, goal)
        rec.dt = cfg.LOOP_MS / 1000.0
        arena = Arena(cfg, rows, cols, dynamics.obstacles if dynamics else obstacles)
        twin = Twin(cfg, arena, start, heading, noise, seed, rec if record else None)

        def on_state(s):
            twin.state = s

        layer = NodeLayer(twin, cfg, start, heading, on_state)
        twin.layer = layer
        if record:
            rec.frames[0].node, rec.frames[0].heading = start, heading
        state = {"belief": set()}

        def tick():
            if dynamics:
                new = dynamics.step(layer.node)
                if new != arena.obstacles:
                    arena.set_obstacles(new)
                    rec.add_event("world", frozenset(new))

        def do(cmd):
            layer.do(cmd)
            rec.commands.append(cmd)
            rec.add_event("cmd", cmd)
            if cmd == 'F':
                tick()

        def blocked_ahead():
            hit = layer.blocked_ahead()
            ahead = grid_nav.step(layer.node, layer.heading)
            rec.n_sonar += 1
            rec.add_event("sonar", (ahead, hit, layer.last_sonar_cm))
            if hit:
                rec.add_event("learn", ahead)
                if navigator is None:
                    state["belief"] = state["belief"] | {ahead}
                    rec.add_event("belief", frozenset(state["belief"]))
                tick()
            return hit

        def on_belief(s):
            state["belief"] = set(s)
            rec.add_event("belief", frozenset(s))

        try:
            if navigator is None:
                status, node, hd = grid_nav.navigate(start, heading, goal, do, blocked_ahead, set())
            else:
                nav = navigator(lambda: twin.t_ms / 1000.0,
                                lambda snap: rec.add_event("plan", snap),
                                on_belief,
                                lambda name: rec.add_event("phase", name))
                status, node, hd = nav(start, heading, goal, do, blocked_ahead)
        except TwinCrash:
            status = None
            rec.outcome, rec.detail = "CRASH", "body hit an obstacle box"
        except NodeFault as e:
            status = None
            rec.outcome, rec.detail = "LOST", e.kind
        rec.final_obstacles = frozenset(arena.obstacles)
        if status is not None:
            judge(rec, status, twin.at_node(goal) if status == grid_nav.ARRIVED else True)
        twin.stop()
        rec.sim_time = twin.t_ms / 1000.0
        rec.odo = twin.odo
        rec.final_xy = (twin.x, twin.y)
        if record:
            twin.state = 'IDLE' if rec.success else rec.outcome
            for _ in range(25):                        # let it coast to a stop
                try:
                    twin._tick()
                except TwinCrash:
                    pass
        rec.add_event("done", rec.outcome)
        rec.belief = state["belief"]
        return rec
    finally:
        grid_nav.ROWS, grid_nav.COLS = old


if __name__ == "__main__":
    r = run_mission({(1, 1), (2, 1)}, start=(0, 0), heading=grid_nav.S, goal=(2, 2))
    print(r.outcome, "".join(r.commands), "%.1f s  %.0f cm" % (r.sim_time, r.odo),
          "learned", sorted(r.belief))
