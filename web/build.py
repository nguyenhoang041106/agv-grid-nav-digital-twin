"""Assemble the static site: python web/build.py [--out site]

Needs `npm install` in web/ first (provides Pyodide, which is served by the site
itself, so the page depends on no third-party server).
"""

import argparse
import glob
import json
import os
import shutil
import sys

WEB = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(WEB)
SIM = os.path.join(ROOT, "simulation")
STATIC = ("index.html", "style.css", "app.js", "draw.js", "video.js", "worker.js")
PYODIDE = ("pyodide.mjs", "pyodide.asm.mjs", "pyodide.asm.wasm", "python_stdlib.zip",
           "pyodide-lock.json")


def build(out, pyodide_dir):
    shutil.rmtree(out, ignore_errors=True)
    for d in ("py/runs", "pyodide"):
        os.makedirs(os.path.join(out, d))
    for f in STATIC:
        shutil.copy(os.path.join(WEB, f), out)
    for f in PYODIDE:
        shutil.copy(os.path.join(pyodide_dir, f), os.path.join(out, "pyodide"))

    sources = [os.path.join(ROOT, "grid_nav.py"), os.path.join(WEB, "bridge.py")]
    sources += [p for p in glob.glob(os.path.join(SIM, "*.py"))
                if not os.path.basename(p).startswith("test_")]
    runs = glob.glob(os.path.join(SIM, "results", "real_runs", "*.txt"))
    manifest = []
    for src, sub in [(s, "") for s in sources] + [(r, "runs/") for r in runs]:
        name = sub + os.path.basename(src)
        shutil.copy(src, os.path.join(out, "py", name))
        manifest.append(name)
    with open(os.path.join(out, "py", "manifest.json"), "w") as f:
        json.dump(sorted(manifest), f)

    # results of the video comparison (simulation/video/report.py and plots.py)
    results = os.path.join(SIM, "results", "video_compare")
    shutil.copytree(os.path.join(results, "tracks"), os.path.join(out, "video", "tracks"))
    for f in glob.glob(os.path.join(results, "*.png")) + [os.path.join(results, "metrics.json")]:
        shutil.copy(f, os.path.join(out, "video"))

    # recording that plays while Python is still loading
    for p in (WEB, SIM, ROOT):
        sys.path.insert(0, p)
    import bridge
    default = bridge.drive(json.dumps({"rows": 3, "cols": 3, "obstacles": [[1, 0]]}))
    with open(os.path.join(out, "default.json"), "w") as f:
        f.write(default)
    open(os.path.join(out, ".nojekyll"), "w").close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default=os.path.join(ROOT, "site"))
    ap.add_argument("--pyodide", default=os.path.join(WEB, "node_modules", "pyodide"))
    a = ap.parse_args()
    build(a.out, a.pyodide)
    print("site built in", a.out)
