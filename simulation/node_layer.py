# node_layer.py -- the layer between grid_nav.navigate() and the wheels.
#
# grid_nav thinks in NODES and COMMANDS ('F','L','R','U'). The robot only has
# 5 IR sensors, a sonar and two PWM motors. This file turns one command into
# sensor-driven motion, and one sonar question into a yes/no.
#
# It is written against a tiny hardware interface ("HAL"), so the SAME class
# drives the digital twin (twin.Twin) and can drive the real ESP32:
#
#     hal.read_ir()      -> list of 5 bools, True = sensor on tape (pin LOW)
#     hal.drive(l, r)    -> signed PWM, exactly like drive() in v3.3
#     hal.stop()
#     hal.ping_cm()      -> one HC-SR04 reading in cm, 999.0 = no echo
#     hal.now_ms()       -> a millisecond clock
#     hal.since(t0)      -> ms elapsed since t0 (ticks_diff on the ESP32)
#     hal.wait_ms(ms)    -> sleep (the twin advances its physics instead)
#
# MicroPython-safe: only imports grid_nav, no typing, no dataclasses.
# `cfg` is any object with the attributes used below (see agv_config.Config).
#
# ---------------------------------------------------------------------------
# STATE MACHINE
#
#   do('F')   IDLE -> FOLLOW -> CREEP -> SETTLE -> IDLE
#       FOLLOW  v3.3 PD line follower. Junctions are ignored for HOP_BLIND_MS
#               (the bar is still leaving the old node). Then a junction is
#               is_junction() true for JUNCTION_DEBOUNCE loops in a row:
#               >= JUNCTION_MIN_SENSORS on tape (crossing, or a T met from its
#               stem), OR >= JUNCTION_EDGE_MIN on tape with an OUTER sensor
#               among them (one-sided: a corner, or an edge T met along the
#               edge). Added Nov 18: on the real 4.5 cm tape a one-sided
#               junction often reads only 3 (e.g. 00111), so corners were missed.
#               No junction within HOP_TIMEOUT_MS -> NodeFault('HOP_TIMEOUT').
#       CREEP   The bar sits 6.35 cm ahead of the axle, so the axle is still
#               short of the node. Drive straight at FWD_PWM for the TIME that
#               equals NODE_CREEP_CM (no encoders: time = cm / FWD_SPEED_CM_S).
#       SETTLE  stop, wait STEP_PAUSE_MS so the robot is really standing.
#
#   do('L'/'R'/'U')   IDLE -> TURN_BLIND -> TURN_SEARCH -> SETTLE -> IDLE
#       TURN_BLIND   timed spin at TURN_PWM for (angle - TURN_SEARCH_WINDOW_DEG).
#                    Sensors are ignored, so a U-turn does not stop on the
#                    crossing line at 90 deg.
#       TURN_SEARCH  slow spin at TURN_SEARCH_PWM until the line is centred
#                    or just past centre (middle sensor + at least one more on,
#                    error not on the incoming side, TURN_SEARCH_DEBOUNCE loops
#                    in a row).
#                    Nothing found in TURN_SEARCH_TIMEOUT_MS -> NodeFault.
#
#   blocked_ahead()   IDLE -> SONAR -> IDLE
#       SONAR   SONAR_SAMPLES pings, SONAR_PERIOD_MS apart, take the median,
#               blocked if median <= SONAR_BLOCK_CM. Called by navigate() after
#               the turn and before 'F' -- exactly ONE check per decision.
# ---------------------------------------------------------------------------

import grid_nav

NONE = 0
LEFT = 1
RIGHT = 2


def is_junction(on, c):
    """True if this IR reading looks like a node (see FOLLOW above).
    A straight line never lights an OUTER sensor together with two others:
    the tape is narrower than the 4.44 cm from the middle to an outer sensor."""
    n = 0
    for b in on:
        if b:
            n += 1
    if n >= c.JUNCTION_MIN_SENSORS:
        return True
    return c.JUNCTION_EDGE_MIN > 0 and n >= c.JUNCTION_EDGE_MIN and (on[0] or on[-1])


def line_error(on, weights):
    """Same as v3.3: (number of sensors on tape, weighted average error)."""
    n = 0
    s = 0
    for i in range(len(on)):
        if on[i]:
            n += 1
            s += weights[i]
    if n == 0:
        return 0, 0.0
    return n, s / n                       # + = line is on the right


class LineFollower:
    """The PD(I) steering of v3.3 autonomous(), one call per 10 ms loop."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self, seen_line=True):
        self.last_seen = NONE
        self.seen_line = seen_line        # on the grid we always start on a line
        self.lost_t0 = None
        self.fresh = True
        self.last_err = 0.0
        self.integ = 0.0
        self.d_filt = 0.0
        self.n = 0
        self.err = 0.0

    def step(self, on, hal, dt_s):
        """One control step -> (left_pwm, right_pwm). (0, 0) means stop."""
        c = self.cfg
        n, err = line_error(on, c.SENSOR_WEIGHTS)
        self.n = n
        self.err = err
        if n > 0:
            self.seen_line = True

        if n == 0:                                    # ---- line lost
            self.fresh = True
            if not self.seen_line:
                return 0, 0
            if self.lost_t0 is None:
                self.lost_t0 = hal.now_ms()
            lost = hal.since(self.lost_t0)
            if lost >= c.RECOV_TIME_MS:
                return 0, 0
            if self.last_seen == LEFT:
                return -c.RECOVERY_PWM, c.RECOVERY_PWM
            if self.last_seen == RIGHT:
                return c.RECOVERY_PWM, -c.RECOVERY_PWM
            if lost < c.LOST_STRAIGHT_MS:
                return c.BASE_PWM, c.BASE_PWM
            return 0, 0

        self.lost_t0 = None                           # ---- line visible: PD(I)
        if dt_s < 0.001:
            dt_s = 0.001
        if self.fresh:
            self.last_err = err
            self.integ = 0.0
            self.d_filt = 0.0
            self.fresh = False
        self.integ += err * dt_s
        if c.KI > 0:
            lim = c.I_LIMIT / c.KI
            if self.integ > lim:
                self.integ = lim
            elif self.integ < -lim:
                self.integ = -lim
        d_raw = (err - self.last_err) / dt_s
        self.d_filt = c.D_SMOOTH * self.d_filt + (1.0 - c.D_SMOOTH) * d_raw
        self.last_err = err
        u = c.KP * err + c.KI * self.integ + c.KD * self.d_filt

        speed = c.BASE_PWM * (c.JUNCTION_FACTOR if n >= 3 else 1.0)
        left = speed + u                              # err > 0 -> left faster
        right = speed - u
        if not c.ALLOW_REVERSE:
            if left < 0:
                left = 0
            if right < 0:
                right = 0
        if err < -0.25:
            self.last_seen = LEFT
        elif err > 0.25:
            self.last_seen = RIGHT
        else:
            self.last_seen = NONE
        return left, right


class NodeFault(Exception):
    """The node layer could not finish a command (robot is lost)."""

    def __init__(self, kind):
        super().__init__(kind)        # MicroPython has no Exception.__init__
        self.kind = kind


class NodeLayer:
    """Gives grid_nav.navigate() its two callbacks: do(cmd), blocked_ahead()."""

    def __init__(self, hal, cfg, node, heading, on_state=None):
        self.hal = hal
        self.cfg = cfg
        self.node = node                  # where the robot BELIEVES it is
        self.heading = heading
        self.follower = LineFollower(cfg)
        self.on_state = on_state          # optional callback(state_name)
        self.state = 'IDLE'
        self.last_sonar_cm = 999.0
        self.pings = 0

    # ------------------------------------------------------------ public API
    def do(self, cmd):
        if cmd == 'F':
            self._forward()
        elif cmd == 'L':
            self._turn(90.0, True)
        elif cmd == 'R':
            self._turn(90.0, False)
        elif cmd == 'U':
            self._turn(180.0, self.cfg.UTURN_LEFT)
        else:
            raise ValueError("unknown command")
        self.node, self.heading = grid_nav.apply_cmd(self.node, self.heading, cmd)
        self._set('IDLE')

    def blocked_ahead(self):
        c = self.cfg
        self._set('SONAR')
        self.hal.stop()
        readings = []
        for _ in range(c.SONAR_SAMPLES):
            readings.append(self.hal.ping_cm())
            self.pings += 1
            self.hal.wait_ms(c.SONAR_PERIOD_MS)
        readings.sort()
        self.last_sonar_cm = readings[len(readings) // 2]      # median
        self._set('IDLE')
        return self.last_sonar_cm <= c.SONAR_BLOCK_CM

    # ------------------------------------------------------------ internals
    def _set(self, state):
        self.state = state
        if self.on_state:
            self.on_state(state)

    def _settle(self):
        self._set('SETTLE')
        self.hal.stop()
        self.hal.wait_ms(self.cfg.STEP_PAUSE_MS)

    def _forward(self):
        c = self.cfg
        hal = self.hal
        self._set('FOLLOW')
        self.follower.reset(True)
        t0 = hal.now_ms()
        agree = 0
        while True:
            on = hal.read_ir()
            elapsed = hal.since(t0)
            if elapsed > c.HOP_TIMEOUT_MS:
                hal.stop()
                self._set('FAULT')
                raise NodeFault('HOP_TIMEOUT')
            if elapsed >= c.HOP_BLIND_MS and is_junction(on, c):
                agree += 1
                if agree >= c.JUNCTION_DEBOUNCE:
                    break                              # junction confirmed
            else:
                agree = 0
            left, right = self.follower.step(on, hal, c.LOOP_MS / 1000.0)
            hal.drive(left, right)
            hal.wait_ms(c.LOOP_MS)

        self._set('CREEP')                             # put the AXLE on the node
        hal.drive(c.FWD_PWM, c.FWD_PWM)
        hal.wait_ms(int(c.NODE_CREEP_CM / c.FWD_SPEED_CM_S * 1000))
        self._settle()

    def _turn(self, deg, left):
        c = self.cfg
        hal = self.hal
        sl = -1 if left else 1
        self._set('TURN_BLIND')
        blind = deg - c.TURN_SEARCH_WINDOW_DEG
        hal.drive(sl * c.TURN_PWM, -sl * c.TURN_PWM)
        hal.wait_ms(int(blind / c.TURN_RATE_DEG_S * 1000))

        self._set('TURN_SEARCH')
        hal.drive(sl * c.TURN_SEARCH_PWM, -sl * c.TURN_SEARCH_PWM)
        t0 = hal.now_ms()
        mid = len(c.SENSOR_WEIGHTS) // 2
        agree = 0
        while True:
            on = hal.read_ir()
            n, err = line_error(on, c.SENSOR_WEIGHTS)
            # The new line comes in from the side we turn towards, so sl * err
            # falls from +2 to 0 and goes negative if we overshoot. Stop when the
            # line is centred OR already past centre (a wide window that is hard
            # to miss), seen by the middle sensor plus at least one more, on
            # TURN_SEARCH_DEBOUNCE loops in a row (one glitching sensor is not enough).
            if on[mid] and n >= 2 and sl * err <= 0.25:
                agree += 1
                if agree >= c.TURN_SEARCH_DEBOUNCE:
                    break
            else:
                agree = 0
            if hal.since(t0) > c.TURN_SEARCH_TIMEOUT_MS:
                hal.stop()
                self._set('FAULT')
                raise NodeFault('TURN_NO_LINE')
            hal.wait_ms(c.LOOP_MS)
        self._settle()
