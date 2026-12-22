# AGV Grid Navigation with a Digital Twin

Code for an ESP32 automated guided vehicle (AGV) that drives on a 3x3 grid of black-tape nodes,
plans a route with breadth-first search, detects obstacles it does not know in advance and replans.
A PC simulation (digital twin) runs the same navigation code and is compared against logs from the
real robot.

The same navigation brain (`grid_nav.py`) and the same reflex layer (`simulation/node_layer.py`)
run on the real robot (ESP32, MicroPython) and in the simulator (Python 3, pygame).

## Live demo

**[Open the demo in your browser](https://nguyenhoang041106.github.io/agv-grid-nav-digital-twin/)**: add boxes and watch the robot replan, compare the twin with the real robot's logs and videos, or run a small fleet. Nothing to install.

![The robot finds a box and replans](docs/web-demo.gif)

The page runs the same Python files as this repository (through Pyodide); JavaScript only draws. Details are in [`docs/how-it-works.md`](docs/how-it-works.md).

To build it locally:

```
cd web && npm ci && cd ..
python web/tests/test_bridge.py
python web/build.py
python -m http.server -d site 8000     # then open http://localhost:8000
```

## How the robot works

At every node the robot plans a route (BFS), turns toward the next node, makes one sonar check of
the node ahead, and then either drives there or marks the node as blocked and plans again. If no
path is left it stops and reports `NO_PATH`.

| Layer | File | Role |
|---|---|---|
| Planning | `grid_nav.py` | Grid map, BFS, commands `F` (follow the line to the next node), `L` / `R` (turn 90 deg), `U` (turn 180 deg), navigation loop with sonar check and replanning |
| Reflexes | `simulation/node_layer.py` | Turns one command into motor and sensor actions: PD line following, node detection, creep onto the node, turns, sonar |
| Body | `simulation/robot_main.py` (real robot), `simulation/twin.py` (simulation) | Hardware access: motors, 5 IR line sensors, HC-SR04 sonar |

Grid convention: nodes are labelled (row, col). Row 0 is the North edge, so (0,0) is the top-left
node, (0,2) the top-right, (2,0) the bottom-left, (2,2) the bottom-right and (1,1) the centre.
The default mission starts at (0,0) facing South and ends at (2,2).

## Repository layout

```
grid_nav.py              Navigation brain. Runs unchanged on the ESP32 and on the PC.
requirements.txt         Python packages for the simulation.
simulation/
  node_layer.py          Reflex layer (shared by the robot and the simulator).
  robot_main.py          Real-robot body: ESP32 pins, PWM, short brake, IR sensors, sonar,
                         test modes, telemetry log.
  main.py                One-line entry point for the ESP32 (starts robot_main).
  agv_config.py          All simulation parameters.
  sim_core.py, twin.py   Simulator core and the physics model of the robot (digital twin).
  sim_ui.py              Interactive single-robot simulator (pygame).
  recording.py, render.py   Screenshots, video capture and drawing helpers.
  planners.py, sensing.py, navigate_plus.py, worlds.py, explore.py, missions.py, experiments.py
                         Advanced planning (A*, D* Lite, time-aware planning), belief maps,
                         dynamic obstacles, exploration, and the experiment scripts.
  fleet.py, fleet_twin.py, fleet_tasks.py, fleet_ui.py, fleet_experiments.py
                         Fleet of 2-6 AGVs: task allocation, reservation table, conflict-based search.
  telemetry.py, compare.py, real_ui.py, fake_robot.py, build_index.py
                         Real-robot bridge: parse robot logs, compare them with the twin action by
                         action, replay a run next to the twin.
  launcher.py            One menu for all programs.
  test_*.py, run_all_tests.py   Test files and the test runner.
  results/               Experiment tables and charts, and real-robot runs (results/real_runs/).
  README_SIM.md          Detailed technical description.
```

## Run the simulation on a PC

Python 3 is required. Run every command from the repository root (the folder that contains
`grid_nav.py`).

```
pip install -r requirements.txt
python simulation/run_all_tests.py --quick     # expected: 7 of 7 test files passed
python simulation/launcher.py                  # menu with every program
python simulation/sim_ui.py                    # single-robot simulator
python simulation/fleet_ui.py                  # fleet simulator
python simulation/compare.py simulation/results/real_runs/runA_box_1_0.txt --layout 1,0
python simulation/real_ui.py simulation/results/real_runs/runA_box_1_0.txt --layout 1,0
```

`pip install -r requirements.txt` installs pygame-ce, numpy, matplotlib, imageio,
imageio-ffmpeg and pyserial. `pyserial` is only needed to mirror the real robot live over USB
(`python simulation/real_ui.py --port COM5`).

## Use on the real robot (ESP32, MicroPython)

Copy these four files to the root folder of the ESP32 board:

- `grid_nav.py`
- `simulation/node_layer.py`
- `simulation/robot_main.py`
- `simulation/main.py`

`main.py` runs `robot_main.main()` at power-up. The `TEST_MODE` line in `robot_main.py` selects
what the robot does: `'sensors'`, `'sonar'`, `'hop'`, `'spin'`, `'turns'`, `'square'`, or `None` for
the navigation mission. The mission writes a telemetry log (`run_log.txt`) on the board, which can be
replayed and compared with the twin using `compare.py` and `real_ui.py`.

Hardware: ESP32, TB6612FNG motor driver, two DC motors with a caster wheel, a 5-sensor infrared line
array, an HC-SR04 ultrasonic sensor and a 2x18650 battery pack. Grid: 3x3 nodes, 30 cm spacing,
4.5 cm black tape.

## Results

Experiment tables are in `simulation/results/`, and real-robot results in
`simulation/results/real_runs/` (the summary is `real_tests_summary.md`). In the recorded real-robot
runs the robot performed the same actions as the digital twin predicted.

Positions were also measured from videos of the real runs: the twin's path is 1.3 cm RMS from the
robot's over 14 driving runs (worst 3.2 cm). The same videos show one turn-around that stopped short,
which the logs did not. See [`simulation/results/video_compare/`](simulation/results/video_compare/).
