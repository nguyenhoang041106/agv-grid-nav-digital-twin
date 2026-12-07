# launcher.py -- one menu for the whole project.
#
#   python simulation/launcher.py           # show the menu
#   python simulation/launcher.py 3         # start entry 3 directly
#   python simulation/launcher.py --list    # only print the menu
#
# Every entry starts the matching script as its own Python process from the
# project folder (AGV_final), so it is exactly the same as typing the command.

import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def script(name):
    return os.path.join(HERE, name)


def ask(prompt, default=""):
    try:
        s = input("%s%s: " % (prompt, (" [%s]" % default) if default else "")).strip()
    except EOFError:
        s = ""
    return s or default


def default_log():
    for cand in ("run_log.txt", os.path.join("simulation", "run_log.txt")):
        if os.path.exists(os.path.join(ROOT, cand)):
            return cand
    return ""


# ---- the entries: each returns a list of commands (argument lists) ---------
def e_sim(_):
    return [[script("sim_ui.py")]]


def e_fleet(_):
    return [[script("fleet_ui.py")]]


def e_replay(interactive):
    log = default_log()
    if interactive:
        log = ask("log file from the robot (empty = fake robot)", log)
    if not log:
        return [[script("real_ui.py"), "--fake"]]
    cmd = [script("real_ui.py"), log]
    if interactive:
        lay = ask("true obstacle nodes, e.g. 1,1 2,1 (empty = what the sonar reported)")
        if lay:
            cmd += ["--layout"] + lay.split()
    return [cmd]


def e_fake(interactive):
    seed = ask("seed", "0") if interactive else "0"
    return [[script("real_ui.py"), "--fake", seed]]


def e_live(interactive):
    try:
        sys.path.insert(0, HERE)
        import telemetry
        ports = telemetry.list_ports()
    except Exception:
        ports = []
    for dev, desc in ports:
        print("   %s  %s" % (dev, desc))
    if not ports:
        print("   (no serial port found; is the robot plugged in and Thonny closed?  pip install pyserial)")
    port = ask("serial port", ports[0][0] if ports else "") if interactive else (ports[0][0] if ports else "")
    if not port:
        return []
    return [[script("real_ui.py"), "--port", port, "--save", "run_log_live.txt"]]


def e_report(interactive):
    log = default_log()
    if interactive:
        log = ask("log file from the robot", log)
    if not log:
        print("   no log file. Make one with entry 9 first.")
        return []
    return [[script("compare.py"), log]]


def e_charts(_):
    return [[script("experiments.py"), "--charts"], [script("fleet_experiments.py"), "--charts"]]


def e_tests(interactive):
    quick = ask("quick version? (y/n)", "y") if interactive else "y"
    return [[script("run_all_tests.py")] + (["--quick"] if quick.lower().startswith("y") else [])]


def e_fakelog(_):
    return [[script("fake_robot.py"), "--obstacles", "1,1", "2,1", "--noise", "1", "-o", "run_log.txt"]]


MENU = [
    ("1", "Simulator, one robot            (sim_ui.py)", e_sim),
    ("2", "Fleet of 2-6 AGVs               (fleet_ui.py)", e_fleet),
    ("3", "Replay a REAL run next to the twin   (real_ui.py run_log.txt)", e_replay),
    ("4", "Same view with a FAKE robot     (real_ui.py --fake)", e_fake),
    ("5", "LIVE: mirror the robot over USB (real_ui.py --port ...)", e_live),
    ("6", "Text report real vs twin        (compare.py run_log.txt)", e_report),
    ("7", "Redraw all result charts        (experiments.py --charts, fleet_experiments.py --charts)", e_charts),
    ("8", "Run all tests                   (run_all_tests.py)", e_tests),
    ("9", "Write a fake run_log.txt        (fake_robot.py -o run_log.txt)", e_fakelog),
]


def show():
    print()
    print("  AGV final project")
    print("  " + "-" * 60)
    for key, label, _ in MENU:
        print("   %s  %s" % (key, label))
    print("   0  quit")
    print()


def commands_for(key, interactive=False):
    for k, _, fn in MENU:
        if k == key:
            return fn(interactive)
    return None


def run(cmds, dry=False):
    """Run the commands one after the other. Returns the last exit code."""
    rc = 0
    for cmd in cmds:
        if not os.path.exists(cmd[0]):
            print("   missing file:", os.path.relpath(cmd[0], ROOT))
            rc = 2
            continue
        shown = "python " + " ".join([os.path.relpath(cmd[0], ROOT).replace(os.sep, "/")] + cmd[1:])
        print("   > " + shown)
        if dry:
            continue
        try:
            rc = subprocess.call([sys.executable] + cmd, cwd=ROOT)
        except KeyboardInterrupt:
            rc = 130
        if rc:
            print("   (ended with exit code %d)" % rc)
    return rc


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    dry = "--dry-run" in argv
    argv = [a for a in argv if a != "--dry-run"]
    if argv and argv[0] == "--list":
        show()
        return 0
    if argv:                                           # direct start, no questions
        cmds = commands_for(argv[0])
        if cmds is None:
            print("unknown entry", argv[0])
            show()
            return 2
        return run(cmds, dry)
    while True:
        show()
        key = ask("choose")
        if key in ("0", "q", "Q", ""):
            return 0
        cmds = commands_for(key, interactive=True)
        if cmds is None:
            print("   please type a number from the menu")
            continue
        run(cmds, dry)


if __name__ == "__main__":
    sys.exit(main())
