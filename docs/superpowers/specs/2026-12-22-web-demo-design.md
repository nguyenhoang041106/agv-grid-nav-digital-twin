# AGV digital twin: live web demo (design)

Repo: nguyenhoang041106/agv-grid-nav-digital-twin
Date: 2026-12-22
Status: approved 2026-12-22

## Intent

A public link for a CV or application where a visitor can watch the AGV plan, hit an unknown obstacle and replan, with nothing to install. The engineering already exists in the repo; this makes it visible.

## Goals

- Something moves within seconds of opening the page, with no clicks.
- The navigation shown in the browser is the same Python code that the repo runs on the robot and in the simulator.
- Real robot logs are shown next to the twin, differences included.
- Works on a laptop and on a phone. Page text in English.
- The author can explain every part in an interview.

## Non-goals

- No changes to the robot code (`grid_nav.py`, `node_layer.py`, `robot_main.py`).
- Not a port of every desktop feature. Planner comparison, exploration and moving obstacles can come later.
- No server, accounts or saved data.

## Anti-goals

- Rewriting the navigation logic in JavaScript. The demo would then no longer show the real code.
- Claiming more than the data shows, for example hiding where sonar readings differ between robot and twin.

## What the visitor sees

Three tabs.

```
[ Drive ]  [ Real vs twin ]  [ Fleet ]

+---------------------------+   Status: replanning
|  o----o----o              |   Sonar: 18.6 cm, BLOCKED
|  |    |    |              |   Path: (0,0) > (0,1) > ...
|  #----o----o   # = box    |
|  |    |    |              |   [ Play ] [ Speed ]
|  o----o----o              |   [ Noise ] [ Grid size ]
+---------------------------+
```

- **Drive** (opens first, already playing): click a node to add or remove a box, then run. Shows the robot, its five line sensors, the sonar beam, the planned path and a log of decisions. Grid 3x3 by default (the real arena), up to 5x5. Noise uses the twin's existing levels. A crash or "no path" is shown plainly.
- **Real vs twin**: pick a recorded run, replay it beside the twin, with the action table and timing summary that `compare.py` produces.
- **Fleet**: pick one of the six existing scenarios, set the number of robots, watch reservations and task allocation.

## Approaches

| Way of building it | Trade-off |
|---|---|
| **Browser Python (Pyodide) runs the repo code; a new JavaScript canvas draws it** (chosen) | Same code as the robot, good on phones. The drawing is new work, and the first load downloads a Python runtime. |
| Rewrite the simulator in JavaScript | Loads fastest, but it is a second copy that can drift, and it loses the "same code" point. |
| Compile the pygame desktop interface for the web (pygbag) | Reuses the current screens, but they are laid out for a desktop window and fit phones poorly. |

The choice of **A, live web demo** over a line-follower controller lab and a motor control circuit playground was made by the author. The build method above is Claude's call.

## Design decisions

- Hosting: GitHub Pages, deployed by a GitHub Actions workflow from the repo.
- New code lives in `web/`. The workflow copies the Python files at build time, so no second copy is kept in the repo.
- A small Python bridge turns a mission, fleet run or log comparison into JSON. JavaScript only draws it.
- While Python loads, the page plays a recording made at build time.
- `README.md` gets the demo link and one animated preview.
- A short "how it works" document with likely interview questions is added under `docs/`.

## Checked so far (2026-12-22)

Tested with Pyodide under Node, not yet in a real browser:

| Check | Result |
|---|---|
| Load the Python runtime | 1.7 to 2.3 s |
| One twin mission with one box | arrived, 0.02 s |
| The six fleet scenarios | all ran, at most 0.03 s each |
| `compare.py` on `runA_box_1_0.txt` | ran; 8.30 s real against 8.44 s twin |
| pygame or numpy needed | no, for missions and fleet |

Not yet checked: download size and load time in a real browser, phone layout, the other real-run logs.

## Constraint

The physics version of the fleet (`fleet_twin.py`) uses threads, which this browser setup does not provide. The Fleet tab therefore uses the grid-level simulation in `fleet.py` and says so on the page.

## Build stages

Each stage ends with something that can be opened and checked.

1. Bridge and Drive tab.
2. Real vs twin tab.
3. Fleet tab.
4. Phone layout, preview, README, interview notes, publish.

## What the author does

- Approve this design.
- Before publishing: approve the push to the public repo and switch on GitHub Pages in the repo settings.
- Click through each stage and report what looks wrong.

## Left to the builder

Visual style, file names inside `web/`, animation detail and the JSON format.
