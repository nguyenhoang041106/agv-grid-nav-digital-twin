# robot_main.py -- the REAL robot: ESP32 + MicroPython + TB6612FNG.
#
# Files on the ESP32 (copy all four with Thonny):
#   grid_nav.py     the brain   (route planning, F/L/R/U, sonar-check-and-replan loop)
#   node_layer.py   the reflexes (line following to a crossing, creep, turns, sonar)
#   robot_main.py   THIS file   (real pins + test modes + mission settings)
#   main.py         one line:   import robot_main; robot_main.main()
#
# This file is the "body" (HAL = hardware layer) that node_layer.py drives. It
# has exactly the 7 functions node_layer needs: read_ir, drive, stop, ping_cm,
# now_ms, since, wait_ms. In the simulator, twin.py plays this role instead.
#
# HOW TO USE: change TEST_MODE below, save, reset the board. Work through the
# modes IN ORDER; each one checks one thing before the next builds on it.
#   'sensors'  print the 5 IR sensors          -> straight line 2-3 on (4.5 cm tape), crossing 5, T/corner 4
#   'sonar'    print the sonar distance        -> box on the next node about 20 cm = BLOCKED
#   'hop'      one F: follow line to the next crossing and stop with the axle on it
#   'spin'     the robot MEASURES its own turn speed: axle on the centre crossing,
#              it spins 2 turns left, 2 right at TURN_PWM, then 1 left, 1 right at
#              TURN_SEARCH_PWM, timing the 4 tape arms with the middle IR sensor.
#              Results printed and saved to test_log.txt (TURN_RATE_DEG_S comes from this)
#   'turns'    L, R, U, U on the spot (axle on the centre crossing, IR bar on the line
#              ahead) -> after each turn the IR bar is on the new line (middle LED on);
#              the pattern seen after each turn is saved to test_log.txt
#   'square'   drive round the outer ring of the 3x3 grid (start (0,0) facing E)
#   None       THE MISSION: START -> GOAL with sonar checks and replanning
#
# Telemetry: every event is printed as one line starting with '@AGV', e.g.
#   @AGV 12345 START 0,0 S 2,2       (time ms, event, node, heading, goal)
#   @AGV 13010 SONAR 1,0 1 19.8      (node checked, 1 = blocked, median cm)
#   @AGV 15720 CMD F 1,0 S           (command, node and heading AFTER it)
#   @AGV 31200 DONE ARRIVED 2,2 E    (or NO_PATH / FAULT <kind>)
# The PC can read these lines over USB later (replay / mirror in the simulator).

import time
from machine import Pin, PWM, time_pulse_us

import grid_nav
from node_layer import NodeLayer, NodeFault, line_error, is_junction

# ======================================================================
# 0. WHAT TO RUN
# ======================================================================
TEST_MODE = None               # 'sensors' 'sonar' 'hop' 'spin' 'turns' 'square' or None

START = (0, 0)                 # (row, col); row 0 = the edge you call NORTH
START_HEADING = grid_nav.S     # (E only for 'square'; S for the mission) direction the robot faces at START: N, E, S or W
GOAL = (2, 2)
KNOWN_BLOCKED = ()             # nodes known in advance, e.g. ((1, 1),). Normally empty.

START_DELAY_MS = 3000          # time to put the robot down after reset
TELEMETRY = True               # print the @AGV lines
LOG_FILE = 'run_log.txt'       # missions also save the @AGV lines on the ESP32's flash
                               # (no USB cable needed while driving; open it in Thonny
                               # afterwards: View > Files > run_log.txt). None = off.
TEST_LOG_FILE = 'test_log.txt' # 'spin', 'turns' and 'square' save their results here


# ======================================================================
# 1. SETTINGS  (same names and values as simulation/agv_config.py on the PC)
# ======================================================================
class Config:
    # ---- pins (same wiring as v3.3) ----
    PWMA_PIN = 13              # left motor  (TB6612 channel A)
    AIN1_PIN = 12
    AIN2_PIN = 14
    PWMB_PIN = 15              # right motor (TB6612 channel B)
    BIN1_PIN = 4
    BIN2_PIN = 2
    SENSOR_PINS = (34, 32, 33, 25, 27)   # left -> right, LOW = on tape
    TRIG_PIN = 21
    ECHO_PIN = 19
    PWM_FREQ = 1000

    # ---- v3.3 motor + line-follow values ----
    SENSOR_WEIGHTS = (-2, -1, 0, 1, 2)
    MAX_PWM = 200
    MIN_RUN_PWM = 70
    L_SCALE = 1.00
    R_SCALE = 1.05
    BASE_PWM = 150
    JUNCTION_FACTOR = 0.8
    RECOVERY_PWM = 135
    ALLOW_REVERSE = False
    LOOP_MS = 10
    KP = 30.0
    KI = 0.0
    KD = 0.7
    D_SMOOTH = 0.6
    I_LIMIT = 40.0
    RECOV_TIME_MS = 3000
    LOST_STRAIGHT_MS = 1000
    US_TIMEOUT_US = 8000       # about 1.4 m max range
    SONAR_PERIOD_MS = 40
    TURN_PWM = 120
    FWD_PWM = 110
    TURN_RATE_DEG_S = 225.0    # measured in the midterm at TURN_PWM
    FWD_SPEED_CM_S = 18.0      # measured in the midterm at FWD_PWM
    STEP_PAUSE_MS = 200

    # ---- node layer (found with the digital twin; tune on the real grid) ----
    JUNCTION_MIN_SENSORS = 4   # NOT 3: a centred straight line already reads 3
    JUNCTION_EDGE_MIN = 3      # ...or 3 WITH an outer sensor on = corner / edge T (Nov 18:
                               # clean corners read only 00111 and were missed). 0 = off
    JUNCTION_DEBOUNCE = 3      # loops in a row that must agree
    HOP_BLIND_MS = 350         # ignore the crossing we are leaving
    HOP_TIMEOUT_MS = 4000      # no crossing after this -> FAULT
    NODE_CREEP_CM = 5.5        # real robot, = agv_config NODE_CREEP_REAL_CM. Nov 18 with brake: 3.0 stopped 2.5 cm short
    SONAR_BLOCK_CM = 27.0      # box on the next node reads about 20 cm, two nodes away about 50 cm
    SONAR_SAMPLES = 3          # pings per check, the middle one is used
    TURN_SEARCH_WINDOW_DEG = 30.0  # last 30 deg of a turn are slow, looking for the line
    TURN_SEARCH_PWM = 90       # raise to 100 if the wheels stall during the slow search
    TURN_SEARCH_TIMEOUT_MS = 1500
    TURN_SEARCH_DEBOUNCE = 2
    UTURN_LEFT = True

    # ---- real robot only (NOT in agv_config.py; the twin has no such setting) ----
    BRAKE_ON_STOP = True       # stop() = TB6612 short brake (IN1 = IN2 = HIGH) instead of
                               # letting the wheels coast. Nov 18 'spin' test: coasting
                               # carried the robot about 20 deg past the line after every
                               # turn. False = old v3.3 behaviour (coast).


# ======================================================================
# 2. HAL = the hardware layer node_layer.py talks to
# ======================================================================
class HAL:
    def __init__(self, cfg):
        c = self.cfg = cfg
        self.a1 = Pin(c.AIN1_PIN, Pin.OUT, value=0)
        self.a2 = Pin(c.AIN2_PIN, Pin.OUT, value=0)
        self.b1 = Pin(c.BIN1_PIN, Pin.OUT, value=0)
        self.b2 = Pin(c.BIN2_PIN, Pin.OUT, value=0)
        self.pa = PWM(Pin(c.PWMA_PIN), freq=c.PWM_FREQ, duty_u16=0)
        self.pb = PWM(Pin(c.PWMB_PIN), freq=c.PWM_FREQ, duty_u16=0)
        self.ir = [Pin(p, Pin.IN) for p in c.SENSOR_PINS]
        self.trig = Pin(c.TRIG_PIN, Pin.OUT, value=0)
        self.echo = Pin(c.ECHO_PIN, Pin.IN)
        self._next = time.ticks_ms()
        self.stop()

    # ---- sensors ----
    def read_ir(self):
        return [p.value() == 0 for p in self.ir]          # True = on tape

    def ping_cm(self):
        """One HC-SR04 reading in cm, 999.0 = no echo. The robot is standing
        still when this is called, so a blocking read is fine."""
        self.trig.value(0)
        time.sleep_us(2)
        self.trig.value(1)
        time.sleep_us(10)
        self.trig.value(0)
        dur = time_pulse_us(self.echo, 1, self.cfg.US_TIMEOUT_US)
        if dur <= 0:
            return 999.0
        d = dur * 0.0343 / 2.0
        if d < 2.0 or d > 200.0:
            return 999.0
        return d

    # ---- motors (same as v3.3 drive / _shape / _set_motor) ----
    def _motor(self, in1, in2, pwm, v, scale):
        d = int(abs(v) * scale + 0.5)
        if d > self.cfg.MAX_PWM:
            d = self.cfg.MAX_PWM
        if v > 0:
            in1.value(1)
            in2.value(0)
        elif v < 0:
            in1.value(0)
            in2.value(1)
        else:
            in1.value(0)
            in2.value(0)
            d = 0
        pwm.duty_u16(d * 257)

    def _shape(self, v):
        m = self.cfg.MIN_RUN_PWM
        if 0 < v < m:
            return m
        if -m < v < 0:
            return -m
        return v

    def drive(self, left, right):
        c = self.cfg
        self._motor(self.a1, self.a2, self.pa, self._shape(int(left)), c.L_SCALE)
        self._motor(self.b1, self.b2, self.pb, self._shape(int(right)), c.R_SCALE)

    def stop(self):
        # TB6612FNG truth table: IN1 = IN2 = HIGH -> short brake (the motor's own
        # back-EMF stops it fast; no current is taken from the battery);
        # IN1 = IN2 = LOW -> the wheels coast to a stop (v3.3).
        v = 1 if self.cfg.BRAKE_ON_STOP else 0
        for p in (self.a1, self.a2, self.b1, self.b2):
            p.value(v)
        self.pa.duty_u16(0)
        self.pb.duty_u16(0)

    # ---- time ----
    def now_ms(self):
        return time.ticks_ms()

    def since(self, t0):
        return time.ticks_diff(time.ticks_ms(), t0)

    def wait_ms(self, ms):
        """A control-loop tick (ms == LOOP_MS) is scheduled: calls come every
        `ms`, even though the loop body itself takes 1-2 ms. Any other wait is a
        duration (creep, blind part of a turn, settle pause, sonar gap) and
        always lasts the whole `ms`, however long the program was busy before."""
        now = time.ticks_ms()
        if ms != self.cfg.LOOP_MS:
            self._next = time.ticks_add(now, ms)
            time.sleep_ms(ms)
            return
        self._next = time.ticks_add(self._next, ms)
        w = time.ticks_diff(self._next, now)
        if w <= 0 or w > ms:              # late, or the first call after a pause
            self._next = time.ticks_add(now, ms)
            w = ms
        time.sleep_ms(w)


# ======================================================================
# 3. TELEMETRY
# ======================================================================
def _n(node):
    return "%d,%d" % node


_logf = None


def log(*parts):
    if not TELEMETRY:
        return
    line = " ".join(["@AGV", str(time.ticks_ms())] + [str(p) for p in parts])
    print(line)
    if _logf is not None:
        _logf.write(line + "\n")      # only called while the robot is standing still


# ======================================================================
# 4. THE MISSION (and the commands it sends)
# ======================================================================
def run_mission(hal, cfg, start, heading, goal, known=()):
    """Drive start -> goal. Returns (status, node, heading, commands).
    status = 'ARRIVED', 'NO_PATH' or 'FAULT <kind>'."""
    layer = NodeLayer(hal, cfg, start, heading)
    cmds = []

    def do(cmd):
        layer.do(cmd)
        cmds.append(cmd)
        log("CMD", cmd, _n(layer.node), grid_nav.HEADING_NAMES[layer.heading])

    def blocked_ahead():
        hit = layer.blocked_ahead()
        ahead = grid_nav.step(layer.node, layer.heading)
        log("SONAR", _n(ahead), 1 if hit else 0, "%.1f" % layer.last_sonar_cm)
        return hit

    global _logf
    if LOG_FILE and TELEMETRY:
        _logf = open(LOG_FILE, "w")
    try:
        log("START", _n(start), grid_nav.HEADING_NAMES[heading], _n(goal))
        try:
            status, node, hd = grid_nav.navigate(start, heading, goal, do, blocked_ahead, set(known))
        except NodeFault as e:
            hal.stop()
            status, node, hd = "FAULT " + e.kind, layer.node, layer.heading
        hal.stop()
        log("DONE", status, _n(node), grid_nav.HEADING_NAMES[hd])
    finally:
        if _logf is not None:
            _logf.close()
            _logf = None
    return status, node, hd, cmds


# ======================================================================
# 5. TEST MODES
# ======================================================================
def test_sensors(hal, cfg):
    print("IR left->right, 1 = on tape. Expect: straight 1-2, corner 3-4 with an outer one, crossing 5")
    while True:
        on = hal.read_ir()
        n, err = line_error(on, cfg.SENSOR_WEIGHTS)
        kind = "NODE" if is_junction(on, cfg) else ("line" if n else "no line")
        print("".join("1" if b else "0" for b in on), "n=%d err=%+.2f" % (n, err), kind)
        time.sleep_ms(200)


def test_sonar(hal, cfg):
    print("sonar median of %d pings; BLOCKED if <= %.0f cm" % (cfg.SONAR_SAMPLES, cfg.SONAR_BLOCK_CM))
    while True:
        r = []
        for _ in range(cfg.SONAR_SAMPLES):
            r.append(hal.ping_cm())
            time.sleep_ms(cfg.SONAR_PERIOD_MS)
        r.sort()
        m = r[len(r) // 2]
        print("pings", ["%.1f" % x for x in r], "median %.1f" % m,
              "BLOCKED" if m <= cfg.SONAR_BLOCK_CM else "clear")
        time.sleep_ms(250)


def _bits(on):
    return "".join("1" if b else "0" for b in on)


class _TestLog:
    """Prints a line and also keeps it in test_log.txt on the ESP32's flash, so a
    battery run (no USB cable) can be read afterwards in Thonny."""
    def __init__(self):
        self.f = open(TEST_LOG_FILE, "w") if TEST_LOG_FILE else None

    def say(self, *parts):
        line = " ".join(str(p) for p in parts)
        print(line)
        if self.f is not None:
            self.f.write(line + "\n")

    def close(self):
        if self.f is not None:
            self.f.close()
            self.f = None


def test_spin(hal, cfg, out=None):
    """Spin on the centre crossing and time the 4 tape arms with the MIDDLE IR
    sensor. One arm every 90 deg, so deg/s = 90 * arms / time. Uneven gaps mean
    the axle is wandering off the crossing while it spins."""
    own = out is None
    if own:
        out = _TestLog()
    mid = len(cfg.SENSOR_PINS) // 2
    out.say("SPIN start: axle on the centre crossing, robot facing along a line")
    plan = (("L", cfg.TURN_PWM, True, 2), ("R", cfg.TURN_PWM, False, 2),
            ("L", cfg.TURN_SEARCH_PWM, True, 1), ("R", cfg.TURN_SEARCH_PWM, False, 1))
    try:
        for name, pwm, left, revs in plan:
            sl = -1 if left else 1
            need = 4 * revs + 1                 # arm edges to see (first one after the start-up)
            hits = []
            was_on = True                       # it starts on a line
            off_count = 0
            hal.drive(sl * pwm, -sl * pwm)
            t0 = time.ticks_ms()
            timeout = 5000 * revs + 4000       # ms; far more than a healthy spin needs
            while len(hits) < need:
                on = hal.read_ir()[mid]
                now = time.ticks_ms()
                if not on:
                    off_count += 1
                elif not was_on and off_count >= 3:   # a NEW arm reaches the middle sensor
                    hits.append(time.ticks_diff(now, t0))
                if on:
                    off_count = 0
                was_on = on
                if time.ticks_diff(now, t0) > timeout:
                    break
                time.sleep_ms(2)
            hal.stop()
            time.sleep_ms(1500)                 # let it stand still, then look where it stopped
            after = _bits(hal.read_ir())
            gaps = [hits[i + 1] - hits[i] for i in range(len(hits) - 1)]
            if len(hits) >= 2:
                rate = 90.0 * (len(hits) - 1) * 1000.0 / (hits[-1] - hits[0])
                out.say("SPIN %s pwm %d: %.0f deg/s  (%d arms, gaps ms %s)  after stop %s"
                        % (name, pwm, rate, len(hits), gaps, after))
            else:
                out.say("SPIN %s pwm %d: NO ARMS SEEN in %d ms (stalled or no line)  after stop %s"
                        % (name, pwm, timeout, after))
        out.say("SPIN done. Setting now: TURN_RATE_DEG_S %.0f at TURN_PWM %d, BRAKE_ON_STOP %s"
                % (cfg.TURN_RATE_DEG_S, cfg.TURN_PWM, cfg.BRAKE_ON_STOP))
    finally:
        hal.stop()
        if own:
            out.close()


def run_commands(hal, cfg, cmds, pause_ms=1000):
    layer = NodeLayer(hal, cfg, START, START_HEADING)
    out = _TestLog()
    out.say("TEST", " ".join(cmds), "start IR", _bits(hal.read_ir()))
    c = None
    try:
        for c in cmds:
            t0 = time.ticks_ms()
            layer.do(c)
            ms = time.ticks_diff(time.ticks_ms(), t0)
            log("CMD", c, _n(layer.node), grid_nav.HEADING_NAMES[layer.heading])
            time.sleep_ms(pause_ms)
            out.say("after", c, "IR", _bits(hal.read_ir()), "took %d ms" % ms)
        out.say("done - check where the axle is")
    except NodeFault as e:
        out.say("FAULT", e.kind, "during", c, "IR", _bits(hal.read_ir()))
    finally:
        hal.stop()
        out.close()


# ======================================================================
# 6. ENTRY POINT
# ======================================================================
def main():
    cfg = Config()
    hal = HAL(cfg)
    print("robot_main: TEST_MODE =", TEST_MODE)
    if START_DELAY_MS:
        time.sleep_ms(START_DELAY_MS)
    try:
        if TEST_MODE == 'sensors':
            test_sensors(hal, cfg)
        elif TEST_MODE == 'sonar':
            test_sonar(hal, cfg)
        elif TEST_MODE == 'hop':
            run_commands(hal, cfg, ['F'])
        elif TEST_MODE == 'spin':
            test_spin(hal, cfg)
        elif TEST_MODE == 'turns':
            run_commands(hal, cfg, ['L', 'R', 'U', 'U'], pause_ms=3000)
        elif TEST_MODE == 'square':
            # outer ring of the 3x3 grid, clockwise, from (0,0) facing E
            run_commands(hal, cfg, ['F', 'F', 'R'] * 4, pause_ms=300)
        elif TEST_MODE is None:
            run_mission(hal, cfg, START, START_HEADING, GOAL, KNOWN_BLOCKED)
        else:
            print("unknown TEST_MODE", TEST_MODE)
    except KeyboardInterrupt:
        pass
    finally:
        hal.stop()                 # never leave the motors running


if __name__ == "__main__":
    main()
