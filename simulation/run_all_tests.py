# run_all_tests.py -- run every simulation/test_*.py and print one summary.
#
#   python simulation/run_all_tests.py            # everything (test_fleet alone takes about 3 min)
#   python simulation/run_all_tests.py --quick    # passes --quick to the tests that have it
#   python simulation/run_all_tests.py --only twin telemetry
#   python simulation/run_all_tests.py -v         # show the full output of every test
#
# Each test file runs as its own Python process from the project folder, with
# SDL_VIDEODRIVER=dummy so the pygame tests need no window. A test FAILS when
# its exit code is not 0 or its output contains a Python traceback.

import glob
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
QUICK_AWARE = ("test_fleet.py", "test_telemetry.py")     # tests that understand --quick


def find_tests(only=()):
    files = sorted(glob.glob(os.path.join(HERE, "test_*.py")))
    if only:
        files = [f for f in files if any(o in os.path.basename(f) for o in only)]
    return files


def last_line(out):
    for ln in reversed(out.splitlines()):
        ln = ln.strip()
        if ln and "pygame" not in ln and "ALSA" not in ln:
            return ln
    return ""


def run_one(path, quick=False, timeout=1800, verbose=False):
    """-> (ok, seconds, summary line, full output)"""
    name = os.path.basename(path)
    cmd = [sys.executable, path]
    if quick and name in QUICK_AWARE:
        cmd.append("--quick")
    env = dict(os.environ)
    env.setdefault("SDL_VIDEODRIVER", "dummy")
    env.setdefault("SDL_AUDIODRIVER", "dummy")
    env["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"
    env["PYTHONUNBUFFERED"] = "1"
    t0 = time.time()
    try:
        p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           timeout=timeout)
        out = p.stdout.decode("utf-8", "replace")
        ok = p.returncode == 0 and "Traceback (most recent call last)" not in out
        info = last_line(out)
        if p.returncode != 0:
            info = "exit code %d: %s" % (p.returncode, info)
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or b"").decode("utf-8", "replace")
        ok, info = False, "TIMEOUT after %d s" % timeout
    dt = time.time() - t0
    if verbose:
        print(out)
    return ok, dt, info, out


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Run every simulation/test_*.py.")
    ap.add_argument("--quick", action="store_true", help="shorter runs where a test supports it")
    ap.add_argument("--only", nargs="*", default=(), help="only tests whose file name contains one of these")
    ap.add_argument("--timeout", type=int, default=1800, help="seconds per test file")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args(argv)
    tests = find_tests(a.only)
    if not tests:
        print("no test_*.py found in", HERE)
        return 2
    print("running %d test file(s) with %s" % (len(tests), sys.executable))
    results = []
    for path in tests:
        name = os.path.basename(path)
        sys.stdout.write("  %-24s ... " % name)
        sys.stdout.flush()
        ok, dt, info, out = run_one(path, a.quick, a.timeout, a.verbose)
        print("%s  %6.1f s  %s" % ("ok  " if ok else "FAIL", dt, info[:90]))
        results.append((name, ok, dt, info, out))
    bad = [r for r in results if not r[1]]
    for name, ok, dt, info, out in bad:
        if not a.verbose:
            print()
            print("=" * 20, name, "(last 25 lines)", "=" * 20)
            print("\n".join(out.splitlines()[-25:]))
    print()
    print("=" * 72)
    print("%-24s %-6s %8s  %s" % ("test file", "result", "time", "last line"))
    for name, ok, dt, info, out in results:
        print("%-24s %-6s %6.1f s  %s" % (name, "ok" if ok else "FAIL", dt, info[:80]))
    print("=" * 72)
    print("%d of %d test files passed, %.0f s in total%s" % (
        len(results) - len(bad), len(results), sum(r[2] for r in results),
        "" if not bad else "   FAILED: " + ", ".join(r[0] for r in bad)))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
