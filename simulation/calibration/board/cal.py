# cal.py -- calibration tests for the ESP32 AGV. MicroPython, no encoders, no Wi-Fi.
#
# Board files needed: cal.py, main.py (from this folder), plus grid_nav.py,
# node_layer.py and robot_main.py, which are already on the robot.
# Everything is written to cal_log.csv on the board. Copy that one file to the PC.
#
# Tests that stand still (USB cable, typed in the Thonny shell):
#   cal.ir('fit')                   slide the robot across a tape along a ruler
#   cal.cone('fit', 20)             box 20 cm ahead, moved sideways
#   cal.noise('fit', 'box', 20)     200 pings at a box 20 cm ahead
#   cal.noise('fit', 'empty')       200 pings with nothing within 1 m
# Tests that drive (battery, no cable): arm with the cable, then press BOOT.
#   cal.arm('wheels')    dry run, WHEELS OFF THE GROUND, nothing is saved
#   cal.arm('ladder')    straight over tape stripes   (21 runs)
#   cal.arm('spin')      spin on a crossing           (14 runs)
#   cal.arm('timed')     drive for a fixed time       (13 runs)
#   cal.arm('square')    the outer ring of the grid   (2 runs)
# Short press BOOT = next run (2 s later). Press while driving = stop.
# Long press (2 s) = the last run went wrong: throw it away and run it again.

import gc
import time
from machine import Pin

import grid_nav
import robot_main
from node_layer import NodeLayer, NodeFault

LOG = 'cal_log.csv'
NEXT = 'cal_next.txt'
BOOT_PIN = 0                  # the BOOT button of the ESP32 board (pressed = 0)
COUNTDOWN_MS = 2000
LONG_PRESS_MS = 1500
MAX_EVENTS = 700
STEADY_US = 3000              # a level must last this long to count as an edge
STRIPE_EDGES = 10             # 5 stripes
SPIN_EDGES = 9                # 2 turns, one arm every 90 deg
SETTINGS = ('L_SCALE', 'R_SCALE', 'MAX_PWM', 'MIN_RUN_PWM', 'BASE_PWM', 'TURN_PWM', 'FWD_PWM',
            'TURN_SEARCH_PWM', 'KP', 'KD', 'NODE_CREEP_CM', 'BRAKE_ON_STOP')


def _ladder():
    out = []
    for rnd in range(3):
        for pwm in (70, 90, 105, 120, 150, 135, 190, 170):
            check = pwm in (105, 135, 170)
            if not (check and rnd == 2):
                out.append(('check' if check else 'fit', pwm))
    return out


SPIN = (('fit', 90, 'L'), ('fit', 90, 'R'), ('fit', 120, 'L'), ('fit', 120, 'R'),
        ('check', 105, 'L'), ('check', 105, 'R'), ('fit', 150, 'L'), ('fit', 150, 'R'),
        ('fit', 120, 'L'), ('fit', 120, 'R'), ('check', 135, 'L'), ('check', 135, 'R'),
        ('fit', 120, 'L'), ('fit', 120, 'R'))
TIMED = ((('fit', 110, 3000),) * 5 + (('check', 130, 2500),) * 3 +
         (('check', 90, 3000),) * 2 + (('check', 110, 400),) * 3)
SEQUENCES = {
    'wheels': (('left', 120, 0), ('right', 0, 120), ('both forward', 120, 120),
               ('spin left', -120, 120), ('spin right', 120, -120)),
    'ladder': tuple(_ladder()),
    'spin': SPIN,
    'timed': TIMED,
    'square': (('check',), ('check',)),
}
LADDER_MS = {70: 8000, 90: 4500, 105: 4000, 120: 3500, 135: 3000, 150: 2800,
             170: 2500, 190: 2300}
LETTER = {'ladder': 'L', 'spin': 'S', 'timed': 'T', 'square': 'Q'}


class Stopped(Exception):
    """BOOT was pressed while the robot was driving."""


def _hal():
    return robot_main.HAL(robot_main.Config())


def _button():
    return Pin(BOOT_PIN, Pin.IN, Pin.PULL_UP)


def _log(line):
    with open(LOG, 'a') as f:
        f.write(line + '\n')


# ---------------------------------------------------------------- still tests
def _log_settings():
    """The values this robot runs with, so the PC can compare them with the twin."""
    c = robot_main.Config
    out = []
    for k in SETTINGS:
        v = getattr(c, k, None)
        if v is not None:
            out.append('%s=%s' % (k, int(v) if isinstance(v, bool) else v))
    _log('cfg,' + ','.join(out))


def _ask(prompt):
    """A number typed in the shell, or None for q."""
    while True:
        s = input(prompt).strip()
        if s == 'q':
            return None
        try:
            return float(s.replace(',', '.'))
        except ValueError:
            print('not a number')


def ir(set_, samples=40):
    """set_ = 'fit' or 'check'. Type the ruler reading under the chassis LEFT
    edge (ruler zero on the robot's left, so moving right reads larger)."""
    _check_set(set_)
    hal = _hal()
    while True:
        pos = _ask('ruler reading cm (q = done): ')
        if pos is None:
            return
        counts = [0] * 5
        for _ in range(samples):
            on = hal.read_ir()
            for i in range(5):
                if on[i]:
                    counts[i] += 1
            time.sleep_ms(5)
        _log('ir,%s,%.2f,%d,%s' % (set_, pos, samples, ','.join(str(c) for c in counts)))
        print(''.join('1' if c * 2 > samples else '0' for c in counts))


def _pings(hal, n):
    out = []
    for _ in range(n):
        out.append(hal.ping_cm())
        time.sleep_ms(60)
    return out


def cone(set_, dist_cm, n=20):
    """Box front face dist_cm from the sonar face. Type how far the box centre
    is to the side: + = to the robot's right, - = left."""
    _check_set(set_)
    hal = _hal()
    while True:
        lat = _ask('box centre to the side, cm (q = done): ')
        if lat is None:
            return
        d = _pings(hal, n)
        _log('cone,%s,%.1f,%.1f,%d,%s' % (set_, dist_cm, lat, n, ';'.join('%.1f' % x for x in d)))
        hits = len([x for x in d if dist_cm - 4 <= x <= dist_cm + 15])
        print('box seen in %d of %d pings' % (hits, n))


def noise(set_, kind, true_cm=0, n=200):
    """kind = 'box' (box straight ahead at true_cm) or 'empty' (nothing within 1 m)."""
    _check_set(set_)
    if kind not in ('box', 'empty'):
        raise ValueError("kind is 'box' or 'empty'")
    d = _pings(_hal(), n)
    _log('noise,%s,%s,%.1f,%d,%s' % (set_, kind, true_cm, n, ';'.join('%.1f' % x for x in d)))
    echo = sorted(x for x in d if x < 900)
    if echo:
        print('%d of %d pings had an echo, middle value %.1f cm' % (len(echo), n, echo[len(echo) // 2]))
    else:
        print('no echo in %d pings' % n)


def _check_set(set_):
    if set_ not in ('fit', 'check'):
        raise ValueError("the set is 'fit' or 'check'")


# ---------------------------------------------------------------- driving
def _record(hal, button, left, right, max_ms, edges=None, rising_only=False, gap_ms=None):
    """Drive and note every change of the 5 sensors with its time in us.
    Stops after `edges` steady changes of the middle sensor, after max_ms, when
    no edge came for gap_ms, or when BOOT is pressed. -> (events, n, us, stopped)"""
    pins = hal.ir

    def read():
        m = 0
        for i in range(5):
            if pins[i].value() == 0:
                m |= 1 << i
        return m

    def settled():                # one flicker must not set the starting level
        m = [read() for _ in range(3)]
        return (m[0] & m[1]) | (m[0] & m[2]) | (m[1] & m[2])

    gc.collect()
    last = settled()
    events = [(0, last)]
    steady = level = (last >> 2) & 1
    since = last_edge = seen = n = t = 0
    stopped = False
    hal.drive(left, right)
    t0 = time.ticks_us()
    try:
        while True:
            m = read()
            t = time.ticks_diff(time.ticks_us(), t0)
            n += 1
            if m != last:
                if len(events) < MAX_EVENTS:
                    events.append((t, m))
                last = m
            mid = (m >> 2) & 1
            if mid != level:
                level, since = mid, t
            elif level != steady and t - since >= STEADY_US:
                steady = level
                last_edge = since
                if level or not rising_only:
                    seen += 1
            if edges and seen >= edges:
                break
            if t >= max_ms * 1000 or (gap_ms and t - last_edge >= gap_ms * 1000):
                break
            if button.value() == 0:
                stopped = True
                break
    finally:
        hal.stop()
    return events, n, t, stopped


def _bits(m):
    return ''.join('1' if m >> i & 1 else '0' for i in range(5))


def _run_line(run_id, test, set_, left, right, max_ms, rec):
    events, n, us, _ = rec
    ev = ';'.join('%d:%s' % (t, _bits(m)) for t, m in events)
    _log('run,%s,%s,%s,%d,%d,%d,%d,%d,%s' % (run_id, test, set_, left, right, max_ms, n, us, ev))


class _Watched:
    """The HAL, but BOOT stops a node-layer command."""

    def __init__(self, hal, button):
        self.hal, self.button = hal, button

    def __getattr__(self, name):
        return getattr(self.hal, name)

    def wait_ms(self, ms):
        if self.button.value() == 0:
            self.hal.stop()
            raise Stopped()
        self.hal.wait_ms(ms)


def _square(hal, button, run_id):
    """F F R four times from corner (0,0) facing East, with the firmware's own
    node layer; the time of every command is saved."""
    layer = NodeLayer(_Watched(hal, button), robot_main.Config(), (0, 0), grid_nav.E)
    times, status, stopped = [], 'OK', False
    try:
        for cmd in ('F', 'F', 'R') * 4:
            t0 = time.ticks_ms()
            layer.do(cmd)
            times.append('%s:%d' % (cmd, time.ticks_diff(time.ticks_ms(), t0)))
            time.sleep_ms(300)
    except NodeFault as e:
        status = e.kind
    except Stopped:
        status, stopped = 'STOPPED', True
    except Exception as e:        # e.g. MicroPython cannot build NodeFault (no Exception.__init__)
        status = 'ERROR ' + type(e).__name__
        print(status, e)
    finally:
        hal.stop()
    _log('sq,%s,check,%s,%s' % (run_id, status, ';'.join(times)))
    return not stopped


def run_one(hal, button, test, index):
    """Run step `index` of a sequence. -> False if BOOT stopped it."""
    step = SEQUENCES[test][index]
    if test == 'wheels':
        print('WHEELS', step[0])
        return not _record(hal, button, step[1], step[2], 1000)[3]
    run_id = '%s%d' % (LETTER[test], index + 1)
    print('run', run_id, step)
    if test == 'square':
        return _square(hal, button, run_id)
    set_, pwm = step[0], step[1]
    if test == 'ladder':
        left = right = pwm
        max_ms = LADDER_MS[pwm]
        rec = _record(hal, button, left, right, max_ms, edges=STRIPE_EDGES, gap_ms=2000)
    elif test == 'spin':
        sign = -1 if step[2] == 'L' else 1
        left, right = sign * pwm, -sign * pwm
        max_ms = 8000
        rec = _record(hal, button, left, right, max_ms, edges=SPIN_EDGES, rising_only=True, gap_ms=2500)
    else:
        left = right = pwm
        max_ms = step[2]
        rec = _record(hal, button, left, right, max_ms)
    _run_line(run_id, test, set_, left, right, max_ms, rec)
    if rec[3]:
        _log('discard,%s' % run_id)
    return not rec[3]


def _save_next(test, done):
    with open(NEXT, 'w') as f:
        f.write('%s %d' % (test, done))


def _load_next():
    try:
        with open(NEXT) as f:
            test, done = f.read().split()
        return test, int(done)
    except (OSError, ValueError):
        return None, 0


def arm(test):
    """Choose the driving test and start its sequence from the first run."""
    if test not in SEQUENCES:
        raise ValueError('tests: ' + ', '.join(sorted(SEQUENCES)))
    _save_next(test, 0)
    if test != 'wheels':
        _log_settings()
    print('armed', test, '-', len(SEQUENCES[test]), 'runs. Unplug USB, battery on, press BOOT for each run.')


def status():
    test, done = _load_next()
    print('armed:', test, ' runs done:', done)


def _wait_press(button):
    """Wait for a press and release. -> how long it was held, ms."""
    while button.value() == 0:
        time.sleep_ms(20)
    while button.value() == 1:
        time.sleep_ms(20)
    t0 = time.ticks_ms()
    while button.value() == 0:
        time.sleep_ms(20)
    return time.ticks_diff(time.ticks_ms(), t0)


def main():
    """Started by main.py. Moves nothing until BOOT is pressed."""
    hal = _hal()
    test, done = _load_next()
    if test not in SEQUENCES:
        print("cal: nothing armed. Type e.g. cal.arm('wheels')")
        return
    button = _button()
    print('cal: %s armed, next run %d of %d. Press BOOT.' % (test, done + 1, len(SEQUENCES[test])))
    while True:
        if _wait_press(button) >= LONG_PRESS_MS and done > 0:
            done -= 1
            if test != 'wheels':
                _log('discard,%s%d' % (LETTER[test], done + 1))
            _save_next(test, done)
        if done >= len(SEQUENCES[test]):
            print('cal: %s finished' % test)
            continue
        time.sleep_ms(COUNTDOWN_MS)
        if run_one(hal, button, test, done):
            done += 1
            _save_next(test, done)
