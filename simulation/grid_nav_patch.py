# grid_nav_patch.py -- a PROPOSED change to grid_nav.navigate, kept as a diff.
# It is NOT applied to grid_nav.py. This module can (1) write the diff file and
# (2) build a patched copy in memory so the experiments can measure its effect.
#
# The change: an optional `retries` argument. When no path is left and retries
# remain, the robot forgets its blocked set and looks again instead of stopping.
# retries=0 (the default) behaves exactly like today. MicroPython-safe: no new
# imports, set.clear() and `continue` only.

import difflib
import os
import types

import agv_config  # noqa: F401
import grid_nav

OLD = '''def navigate(node, heading, goal, do, blocked_ahead, blocked):
'''
NEW = '''def navigate(node, heading, goal, do, blocked_ahead, blocked, retries=0):
'''
OLD2 = '''        if path is None:
            return NO_PATH, node, heading
        nxt = path[1]
'''
NEW2 = '''        if path is None:
            if retries > 0 and blocked:
                retries -= 1
                blocked.clear()             # obstacles may have moved: look again
                continue
            return NO_PATH, node, heading
        nxt = path[1]
'''


def _sources():
    path = grid_nav.__file__
    with open(path) as f:
        src = f.read()
    if src.count(OLD) != 1 or src.count(OLD2) != 1:
        raise RuntimeError("grid_nav.py changed: the proposed diff no longer applies")
    return src, src.replace(OLD, NEW).replace(OLD2, NEW2)


def diff_text():
    a, b = _sources()
    return "".join(difflib.unified_diff(a.splitlines(True), b.splitlines(True),
                                        "grid_nav.py", "grid_nav.py (proposed, NOT applied)"))


def patched_module():
    """A copy of grid_nav with the proposal applied (in memory only)."""
    mod = types.ModuleType("grid_nav_patched")
    exec(compile(_sources()[1], "grid_nav_patched", "exec"), mod.__dict__)
    return mod


if __name__ == "__main__":
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "grid_nav_retry.diff")
    with open(out, "w") as f:
        f.write(diff_text())
    print(diff_text())
    print("written:", out)
