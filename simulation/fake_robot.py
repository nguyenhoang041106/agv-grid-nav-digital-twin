# fake_robot.py -- a stand-in for the real robot: it flies a mission on the
# digital twin and prints exactly the '@AGV ...' lines robot_main.py would
# print. Use it to test the telemetry bridge, the comparison and the UI
# before the real robot has driven a single centimetre.
#
#   python simulation/fake_robot.py                         # a run with 2 boxes, to the screen
#   python simulation/fake_robot.py --obstacles 1,1 2,1 --noise 1 --seed 3 -o run_log.txt
#   python simulation/fake_robot.py --thonny                # wrapped like a Thonny shell paste
#   python simulation/fake_robot.py --mode square           # test modes: hop, turns, square
#   python simulation/fake_robot.py --stream                # line by line in real time
#   python simulation/fake_robot.py --port COM7             # ... into a serial port (virtual pair)
#
# What makes it "realistic" (all of it ASSUMED, nothing measured yet):
#   * the twin's noise profile (sonar phantoms and misses, wheel slip, turn error),
#   * a clock that starts at an arbitrary boot time and wraps like ticks_ms(),
#   * each sonar ping waits for its echo (2 x distance / 343 m/s, 8 ms time-out),
#   * a few ms per event for planning and the flash write of run_log.txt,
#   * optional: a robot that is slower or faster than the model (--slow 1.15).
# A twin CRASH has no telemetry of its own (the robot cannot feel a box), so the
# log simply ends without a DONE line, like a run that was picked up by hand.

import random
import sys
import time

from agv_config import DEFAULT, noise_level
import grid_nav
import compare
import telemetry
from telemetry import TAG, TICKS_PERIOD, node_str
import twin as twin_mod

TEST_SCRIPTS = {"hop": ["F"], "turns": ["L", "R", "U", "U"], "square": ["F", "F", "R"] * 4}
EVENT_OVERHEAD_MS = 4          # bfs + print + flash write per telemetry line (assumed)
START_OVERHEAD_MS = 12         # opening run_log.txt (assumed)


def _ping_ms(cm, cfg):
    """Extra time one blocking HC-SR04 read takes on the ESP32 (the twin's
    ping is instant): echo travel time, or the full time-out when nothing echoes."""
    if cm is None or cm > 900:
        return cfg.US_TIMEOUT_US / 1000.0
    return 2.0 * cm / 34.3


def lines_from_recording(rec, cfg=DEFAULT, boot_ms=None, slow=1.0, jitter_ms=6.0, seed=0,
                         with_start=True):
    """A twin Recording -> the list of '@AGV' lines the real robot would print.
    slow: 1.0 = exactly the twin's speed; a float or {'F':..,'L':..,'R':..,'U':..,'SONAR':..}."""
    rng = random.Random(seed * 7919 + 17)
    if boot_ms is None:
        boot_ms = rng.randrange(3200, 9000)           # START_DELAY_MS + boot
    scale = slow if isinstance(slow, dict) else {}
    k_all = 1.0 if isinstance(slow, dict) else float(slow)
    ms = float(boot_ms)
    out = []

    def emit(*parts):
        out.append(" ".join([TAG, str(int(round(ms)) % TICKS_PERIOD)] + [str(p) for p in parts]))

    hn = grid_nav.HEADING_NAMES
    if with_start:
        emit("START", node_str(rec.start), hn[rec.start_heading], node_str(rec.goal))
        ms += START_OVERHEAD_MS
    node, hd = rec.start, rec.start_heading
    for st in compare.steps_of(rec):
        k = scale.get(st.label, 1.0) * k_all
        d = st.dur * 1000.0 * k + EVENT_OVERHEAD_MS
        if jitter_ms:
            d += abs(rng.gauss(0.0, jitter_ms))
        if st.kind == "SONAR":
            d += cfg.SONAR_SAMPLES * _ping_ms(st.cm, cfg)
            ms += d
            emit("SONAR", node_str(st.node), 1 if st.hit else 0, "%.1f" % st.cm)
        else:
            ms += d
            node, hd = st.node, st.heading
            emit("CMD", st.label, node_str(node), hn[hd])
    if with_start:
        ms += 2
        status = compare.status_of(rec)
        if status in (grid_nav.ARRIVED, grid_nav.NO_PATH) or status.startswith("FAULT"):
            emit("DONE", status, node_str(node), hn[hd])
        # CRASH: no DONE line (see the header)
    return out


def fake_run(obstacles=((1, 1), (2, 1)), start=(0, 0), heading=grid_nav.S, goal=None,
             rows=None, cols=None, noise_k=1, seed=0, slow=1.0, jitter_ms=6.0, boot_ms=None,
             cfg=DEFAULT):
    """One fake mission. Returns (lines, twin_recording)."""
    noise = noise_level(noise_k) if noise_k else None
    rec = twin_mod.run_mission(set(obstacles), start, heading, goal, rows, cols, cfg, noise, seed)
    return lines_from_recording(rec, cfg, boot_ms, slow, jitter_ms, seed), rec


def fake_test(mode="square", start=(0, 0), heading=grid_nav.E, rows=None, cols=None,
              noise_k=1, seed=0, slow=1.0, jitter_ms=6.0, boot_ms=None, cfg=DEFAULT):
    """robot_main's TEST_MODE 'hop' / 'turns' / 'square': CMD lines only."""
    cmds = TEST_SCRIPTS[mode] if isinstance(mode, str) else list(mode)
    noise = noise_level(noise_k) if noise_k else None
    rec = compare.twin_script(cmds, start, heading, rows, cols, (), cfg, noise, seed)
    return lines_from_recording(rec, cfg, boot_ms, slow, jitter_ms, seed, with_start=False), rec


def random_layout(seed, rows=3, cols=3, start=(0, 0), goal=None, max_boxes=3):
    """A random obstacle set (never on the start or the goal)."""
    goal = goal or (rows - 1, cols - 1)
    rng = random.Random(seed)
    nodes = [(r, c) for r in range(rows) for c in range(cols) if (r, c) not in (start, goal)]
    rng.shuffle(nodes)
    return set(nodes[:rng.randint(0, max_boxes)])


def thonny_wrap(lines, test_mode=None):
    """The same lines the way they look when copied out of the Thonny shell."""
    head = ["MPY: soft reboot", "robot_main: TEST_MODE = %s" % test_mode]
    tail = ["", "MicroPython v1.29.0 on 2026-03-21; Generic ESP32 module with ESP32",
            'Type "help()" for more information.', ">>> "]
    if test_mode:
        tail.insert(0, "done - check where the axle is")
    return "\n".join([">>> %Run -c $EDITOR_CONTENT", ""] + head + list(lines) + tail) + "\n"


def stream(lines, write, speed=1.0, sleep=time.sleep):
    """Send the lines with the real pauses between them (speed 2 = twice as fast)."""
    last = None
    for ln in lines:
        ms = int(ln.split()[1])
        if last is not None:
            sleep(max(0.0, telemetry.ticks_diff(ms, last)) / 1000.0 / speed)
        last = ms
        write(ln + "\n")


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Fake AGV telemetry from the digital twin.")
    ap.add_argument("--obstacles", nargs="*", default=["1,1", "2,1"], help="e.g. 1,1 2,1 (none: --obstacles)")
    ap.add_argument("--random", action="store_true", help="random layout from --seed")
    ap.add_argument("--start", default="0,0")
    ap.add_argument("--heading", default="S", choices=list("NESW"))
    ap.add_argument("--goal", default=None)
    ap.add_argument("--rows", type=int, default=None)
    ap.add_argument("--cols", type=int, default=None)
    ap.add_argument("--noise", type=int, default=1, help="twin noise level (0 = ideal)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--slow", type=float, default=1.0, help="1.15 = robot 15 %% slower than the twin")
    ap.add_argument("--mode", choices=sorted(TEST_SCRIPTS), help="a test mode instead of a mission")
    ap.add_argument("--thonny", action="store_true", help="wrap like pasted Thonny shell output")
    ap.add_argument("--stream", action="store_true", help="print line by line in real time")
    ap.add_argument("--speed", type=float, default=1.0, help="--stream / --port: time factor")
    ap.add_argument("--port", help="write the lines to this serial port in real time")
    ap.add_argument("-o", "--out", help="write to this file (e.g. run_log.txt)")
    a = ap.parse_args(argv)
    start = telemetry._node(a.start)
    heading = grid_nav.HEADING_NAMES.index(a.heading)
    rows, cols = a.rows or grid_nav.ROWS, a.cols or grid_nav.COLS
    goal = telemetry._node(a.goal) if a.goal else (rows - 1, cols - 1)
    if a.mode:
        lines, rec = fake_test(a.mode, start, heading if a.heading != "S" else grid_nav.E, rows, cols,
                               a.noise, a.seed, a.slow)
    else:
        obs = random_layout(a.seed, rows, cols, start, goal) if a.random else compare.parse_layout(a.obstacles)
        lines, rec = fake_run(obs, start, heading, goal, rows, cols, a.noise, a.seed, a.slow)
    text = thonny_wrap(lines, a.mode) if a.thonny else "\n".join(lines) + "\n"
    if a.out:
        with open(a.out, "w") as f:
            f.write(text)
        print("wrote %d lines to %s  (twin outcome: %s, %s)" % (
            len(lines), a.out, rec.outcome, "".join(rec.commands)))
    elif a.port:
        try:
            import serial
        except ImportError:
            print("needs pyserial:  pip install pyserial")
            return 2
        ser = serial.serial_for_url(a.port, baudrate=115200)
        stream(lines, lambda s: ser.write(s.encode()), a.speed)
        ser.close()
    elif a.stream:
        stream(lines, lambda s: (sys.stdout.write(s), sys.stdout.flush()), a.speed)
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
