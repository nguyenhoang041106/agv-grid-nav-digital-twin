# AGV simulator -- how the pieces fit

Folder layout: `grid_nav.py` in the project root (UNCHANGED), everything below in `simulation/`.

| file | what it is |
|---|---|
| `agv_config.py` | the ONE config: every dimension (cm), v3.3 constant, node-layer parameter, noise profile |
| `node_layer.py` | v3.3 PD line follower + node state machine; exposes `do()` / `blocked_ahead()`; MicroPython-safe, talks to a 7-function HAL |
| `twin.py` | continuous 2D robot (physics, motors, IR bar, sonar cone, failure injection) = the HAL for the simulator; `run_mission()` |
| `recording.py` | frames + events of one mission; grid-mode recording from `sim_core.World` |
| `render.py` | pygame tape-grid renderer for any ROWS x COLS, obstacles, overlays, robot |
| `sim_ui.py` | the UI: grid mode, twin mode, editor, replay, HUD, screenshot, MP4/GIF |
| `failure_study.py` | Monte Carlo: success rate vs noise -> `results/` |
| `sim_core.py` | headless grid simulator (default goal now follows ROWS/COLS) |
| `planners.py` | BFS, A*, D* Lite, TIME planner (costs measured on the twin), one interface, `navigate_bfs/astar/dstar/time` |
| `sensing.py` | belief models: single check, N-of-M, log-odds, expiry / decay |
| `navigate_plus.py` | grid_nav.navigate + any planner + any belief model + patience (for moving obstacles) |
| `worlds.py` | map generators (random, corridors, rooms, wall+gap), `Dynamics` (walkers, appear/disappear, script), `TimedWorld` |
| `explore.py` | exploration mode: map everything, return, optimal run |
| `missions.py` | one `Spec` -> `run_grid()` / `run_twin()`; used by the UI and the experiments |
| `experiments.py` | the big study -> `results/*.md`, `*.csv`, `chart_*.png` |
| `grid_nav_patch.py`, `grid_nav_retry.diff` | PROPOSED change to grid_nav.navigate (not applied) |
| `fleet.py` | Fleet: reservation table, space-time A*, prioritized planning, CBS, joint-space rescue, deadlock / livelock recovery, the fleet executor `FleetSim` |
| `fleet_twin.py` | Fleet: the same executor on 2-6 continuous digital twins; sonar and collision checks see the other AGV bodies |
| `fleet_tasks.py` | Fleet: job queue, greedy / Hungarian allocation, warehouse layout, the six scenario presets, metrics |
| `fleet_ui.py` | Fleet: the fleet UI (coloured AGVs, reserved paths, heatmap, reservation table, dashboard, job queue) |
| `fleet_experiments.py` | Fleet: fleet study -> `results/fleet.md`, `fleet.csv`, `chart_fleet_*.png` |
| `robot_main.py`, `main.py` | the REAL robot: ESP32 HAL (pins, PWM, short brake, IR, HC-SR04), Config, test modes, telemetry to `run_log.txt` / `test_log.txt` |
| `telemetry.py`, `compare.py` | parse the robot's `@AGV` telemetry, run the twin on the same mission, compare action by action |
| `real_ui.py` | replay a real run next to the twin (or live over USB); `fake_robot.py` writes fake logs for testing |
| `build_index.py`, `make_stills.py` | helper scripts that read the real-robot logs (and recorded clips, when present) to build comparison tables, replays and still frames |
| `launcher.py`, `run_all_tests.py` | one menu for every program; run every test file |
| `test_sim_core.py`, `test_twin.py`, `test_sim_ui.py`, `test_planners.py`, `test_fleet.py`, `test_robot_main.py`, `test_telemetry.py` | tests (7 files) |

## Run

    pip install -r requirements.txt        # pygame-ce, numpy, matplotlib, imageio, imageio-ffmpeg (+ pyserial for live mode)
    python simulation/sim_ui.py                      # interactive
    python simulation/sim_ui.py --demo demo.mp4      # scripted demo video (also .gif)
    python simulation/sim_ui.py --shot shot.png      # one screenshot
    python simulation/failure_study.py               # tables + chart in simulation/results/
    python simulation/experiments.py                 # all studies, 1000 seeds (about 25 min on 2 cores)
    python simulation/experiments.py --seeds 100     # quick version
    python simulation/experiments.py --only dynamic,explore
    python simulation/experiments.py --charts        # only redraw the PNG charts from the CSV files
    python simulation/grid_nav_patch.py              # print / rewrite the proposed diff
    python simulation/test_sim_core.py
    python simulation/test_twin.py
    python simulation/test_sim_ui.py
    python simulation/test_planners.py
    python simulation/test_robot_main.py             # the real robot_main.py on the twin
    python simulation/test_telemetry.py

    python simulation/fleet_ui.py                    # FLEET, interactive
    python simulation/fleet_ui.py --demo fleet.mp4   # scripted fleet tour (about 2 min of video, also .gif)
    python simulation/fleet_ui.py --shot a.png --preset crossing --mode twin --planner cbs
    python simulation/fleet_tasks.py                 # all presets x all planners, one line each
    python simulation/fleet_experiments.py --seeds 100   # fleet study (about 4 min on 2 cores)
    python simulation/fleet_experiments.py --charts      # only redraw chart_fleet_*.png from fleet.csv
    python simulation/test_fleet.py                  # 85 checks incl. 1000 stress scenarios (about 3 min)
    python simulation/test_fleet.py --quick          # 200 stress scenarios

The PNG charts are stored in `simulation/results/`. `experiments.py --charts` and
`fleet_experiments.py --charts` redraw them from the CSV files in a few seconds; `failure_study.py`
redraws its own chart.

Headless (no screen): put `SDL_VIDEODRIVER=dummy` in front of the sim_ui / fleet_ui commands.

## UI controls

SPACE run/pause, R restart, arrows left/right = previous/next command, `,` `.` = one frame,
arrows up/down = speed, M = grid/twin, K = next planner (grid_nav, BFS, A*, D* Lite, TIME, EXPLORE+RUN),
J = next belief model, D = dynamic obstacles, X = expanded-nodes overlay, TAB = results viewer,
T = TRUE overlay, B = BELIEF overlay, N = random layout,
C = clear, 0-6 = noise level, S = new noise seed, `[` `]` = columns, `-` `=` = rows, Q/E = start
heading, P = screenshot, V = MP4, G = GIF, H = help.
Mouse: click = toggle obstacle, right-click = goal, shift-click (or middle) = start, drag the timeline = scrub.
Captures go to `simulation/captures/`.

Expanded-nodes overlay: blue tiles = nodes the last search expanded (darker = larger g), orange
outlines = frontier, the number is g (steps from the robot for BFS / A*, steps to the goal for
D* Lite, seconds for TIME). The results viewer shows `simulation/results/*.png`.

In dynamic mode half of the obstacles wander and the others can vanish and come back. With planner
`grid_nav` you see the unchanged navigate (it can give up too early); the other planners run through
`navigate_plus` with expiry 45 s and patience 3.

## Node layer state machine (the same file runs on the real robot)

    do('F')        FOLLOW -> CREEP -> SETTLE
    do('L/R/U')    TURN_BLIND -> TURN_SEARCH -> SETTLE
    blocked_ahead  SONAR (3 pings, median, blocked if <= 27 cm)

* FOLLOW: v3.3 PD follower. Junctions ignored for the first 350 ms; then a junction is
  `is_junction()` true for 3 loops in a row: >= 4 sensors on tape, OR >= 3 on tape with an OUTER
  sensor among them (corners and edge T-junctions on the real 4.5 cm tape, see below).
  No junction in 4 s -> fault.
* CREEP: straight at FWD_PWM for NODE_CREEP_CM / FWD_SPEED_CM_S seconds (time based, no encoders;
  twin 7.0 cm, real robot 5.5 cm with the short brake).
* TURN_BLIND: timed spin at TURN_PWM for (angle - 30 deg). TURN_SEARCH: slow spin (PWM 90) until
  the line is centred or just past centre: middle sensor + at least one more on tape, error not on
  the incoming side, 2 loops in a row (changed with the smarter-navigation work: one glitching sensor could end a turn
  early). Not found in 1.5 s -> fault.

On the ESP32, `robot_main.py` is that HAL (`read_ir, drive, stop, ping_cm, now_ms, since, wait_ms`
on the real pins): it builds `NodeLayer(hal, cfg, start, heading)` and passes `layer.do` and
`layer.blocked_ahead` to the unchanged `grid_nav.navigate`. Board files: `grid_nav.py`,
`node_layer.py`, `robot_main.py`, `main.py`. `TEST_MODE` in robot_main.py selects 'sensors',
'sonar', 'hop', 'spin', 'turns', 'square' or None (mission (0,0) facing S -> (2,2)).

## Things the twin found about the hardware numbers

1. **Junction rule must be >= 4 sensors, not >= 3.** Sensor pitch 2.22 cm is smaller than half the
   tape (2.5 cm), so a robot centred on a straight line already has 3 sensors on tape (90.7 % of
   FOLLOW samples in the twin). Crossings read 5, T-junctions and corners read 4. With >= 3 the
   mission success in the twin is 6.7 %, with >= 4 it is 99.6 % (noise level 1). With >= 5 it is also
   99.6 %, because the newer edge rule (JUNCTION_EDGE_MIN, below) still catches corners and T-junctions.
   It is one number in the config (`JUNCTION_MIN_SENSORS`). On the REAL floor (4.5 cm tape, clean
   corners) this was extended, see "Real robot results" below.
2. **Creep distance.** With 6.35 cm the axle stops 0.9 cm short of the node, with 7.0 cm 0.2 cm short
   (default), with 8.85 cm 1.6 cm past it. The junction is seen at the near edge of the cross tape
   (2.5 cm early) but loop delay + coasting give about 1.9 cm back.
3. **Motor model.** A straight line through the two v3.3 calibration points (18 cm/s at PWM 110,
   225 deg/s at PWM 120 with the 11.43 cm wheelbase) gives v = 0.444 * (PWM - 69.5) cm/s. The zero
   crossing (69.5) agrees with MIN_RUN_PWM = 70, so the two measurements are consistent.

## Model assumptions (not measured on the real robot)

Tape continues 2.5 cm past the outer nodes (the real floor has clean corners); tape 5.0 cm (real
4.5 cm); sonar cone +-15 deg; motor lag 50 ms (the real robot uses a short brake instead); the right
motor is exactly 1/R_SCALE as strong as the left; noise "level 1" values are estimates; the linear
motor model gives about 92 deg/s at PWM 90 (real: 151 deg/s, no stall).

## Real robot results (ESP32, 3x3 tape grid, 30 cm spacing)

Full tables: `results/real_runs/real_tests_summary.md` and `results/junction_rule_real_floor.md`.
Logs and twin comparisons of every recorded run are in `results/real_runs/`.

1. **Short brake.** With "motors off" (coasting) the robot slid 20-25 deg after every turn. The
   TB6612FNG short brake (IN1 = IN2 = HIGH, `BRAKE_ON_STOP = True`) removed the slide.
2. **Spin speed measured by the robot itself** (`TEST_MODE = 'spin'`: the middle sensor times the 4 arms
   of the centre crossing): 209 deg/s at PWM 120, 151 deg/s at PWM 90.
3. **Creep** recalibrated with the brake: 5.5 cm puts the axle on the node (`NODE_CREEP_REAL_CM`).
4. **Junction rule on the real floor.** Real 4.5 cm tape behaves like about 4 cm and the corners are
   clean, so a corner or an edge T lights only 3 sensors (e.g. 00111) and the ">= 4" rule missed every
   corner. New rule: also accept 3 sensors with an outer one (`JUNCTION_EDGE_MIN = 3`). In the twin on
   a real-like floor: old rule 55-61 % of missions correct, new rule 99-100 %; on the default floor the
   results were unchanged in that experiment (150-300 missions). The larger noise study
   (`results/success_vs_noise.md`, 1000 missions) does differ, mostly under heavy noise: at level 6
   success is 76.3 % with the edge rule and 81.9 % without it.
5. **Missions** (start (0,0) facing S, goal (2,2), one unknown box): box on (1,0): BLOCKED at 18.6 cm,
   L F F R F F, ARRIVED in 8.30 s (twin 8.44 s); box on (1,1): F F L F F, ARRIVED in 7.17 s (twin
   7.49 s). In both runs the twin predicted exactly the same actions.

    python simulation/compare.py simulation/results/real_runs/runA_box_1_0.txt --layout 1,0
    python simulation/real_ui.py simulation/results/real_runs/runA_box_1_0.txt --layout 1,0

## Smarter navigation: planners, sensing, dynamic world, exploration

All of this is SIMULATION. Grid mode uses a perfect sonar and a time model; twin mode uses the
assumed noise profile of `agv_config.py`. Numbers are in `results/`.

* **Common planner interface** (`planners.py`): `p = make_planner(name, rows, cols, goal)`,
  `p.set_blocked(node, flag)`, `p.plan(node, heading)`. `planners.navigate(p, ...)` is
  grid_nav.navigate with the planner swapped in; `navigate_bfs` reproduces grid_nav.navigate
  command for command (tested).
* **TIME planner costs are measured**, not guessed: `planners.measure_costs()` runs F, L, R, U and a
  sonar check on a noise-free twin and times them. The grid-mode clock uses the same numbers, and it
  agrees with the twin within 3 % (tested).
* **Belief models** only change how many times `blocked_ahead()` is called and how long the answer
  is believed. They need no change in the robot code below `blocked_ahead()`.
* **Dynamic world rule**: the world changes after a finished `F` and after a BLOCKED check, never
  between a CLEAR check and the hop that follows it. Under this rule no navigator crashed.
* **Does grid_nav.navigate cope?** It never drives into a moved obstacle (it checks before every
  hop), but it never forgets, so it reports NO_PATH too early. `grid_nav_retry.diff` is the smallest
  fix (optional `retries` argument, default 0 = today's behaviour). It is NOT applied.
* **Exploration** uses only `do()` / `blocked_ahead()`. The final run skips the sonar (static world);
  in dynamic mode every hop is checked, in all three phases.

### Smarter-navigation findings (simulation, 1000 seeds per row)

1. All four planners are complete: 100 % correct outcome in grid mode on every map and size.
2. D* Lite makes the same moves as BFS with far less search: 812 vs 28 277 expansions per mission
   on 25x25 (random 20 %). A* and TIME expand least (about 430).
3. The TIME planner gains almost nothing over BFS (time ratio 1.36 vs 1.37 on 12x12 random 20 %):
   grid_nav's "straight first" tie-break already avoids most turns, and unknown obstacles dominate.
4. Sonar threshold: anything from 22 to 45 cm behaves the same; below 20 cm the robot crashes, from
   52 cm it sees the box two nodes away. 27 cm is inside the safe band. 3 pings instead of 1 cut
   false no-paths from 7.0 % to 0.3 % at noise level 2.
5. 2-of-3 confirmation is the most robust belief model (97.3 % at noise level 4 vs 93.7 % single)
   but doubles the sonar checks. Re-checking with patience raises crashes when the sonar can miss.
6. Dynamic world: unchanged grid_nav.navigate never crashed but gives up too early (77-80 % arrive
   with walkers). The 5-line retry diff brings that to 95-96 %, navigate_plus to 96-97 %.
7. Exploration costs 2.8x (3x3) to 6.4x (12x12) the direct mission; the mapped run is 15-31 %
   faster, so mapping pays off only after about 12-19 runs.

## Fleet of 2 to 6 AGVs

All of this is SIMULATION. Nothing in `grid_nav.py`, `twin.py`, `node_layer.py` or any other
earlier file was changed; the fleet modules import or subclass them.

### The model

* **Fleet step.** In one step every AGV makes at most one hop: turn towards the next node, ONE sonar
  check, drive (or learn an obstacle). A step lasts as long as the slowest AGV in it; a step in
  which nobody drives (loading) lasts 1 s. Action times are the ones measured on the twin.
* **Three conflicts are forbidden**: vertex (two AGVs on one node), swap, and following (entering a
  node that another AGV left in the same step). So a node must be empty for one full step before
  somebody else enters it. This is what makes the plan safe for real bodies that turn and drive at
  different speeds, and it means an AGV that fails to move never invalidates the others' current step.
* **Reservation table** (`fleet.Reservations`): (node, step) -> AGV, plus "parked here for ever".
* **Space-time A*** (`plan_agent`): legs (go there, dwell n steps), then either stay on the goal or
  park on a node that nobody needs (never on a station or on another AGV's target).
* **Prioritized planning** (`plan_prioritized`): one AGV after the other. If one finds no path it
  moves to the front and everything is planned again; when an order repeats the order is shuffled;
  as a last resort the failing AGV is HELD (stands still, the others plan around it), so the result
  is always conflict-free.
* **CBS** (`plan_cbs`, up to 4 AGVs): optimal sum of costs. Every vertex or following conflict
  becomes two children with one extra (AGV, node, step) constraint; no edge constraints are needed.
  Falls back to prioritized when the node / time limit (20 000 nodes, 1 s) is hit.
* **Independent** mode: every AGV follows its own shortest path, no coordination at all. Only the
  safety interlock (below) and the deadlock recovery keep it running. It is the baseline.
* **Safety interlock** in the executor, independent of the planner: a hop is only released if the
  target node was empty at the start of the step and no other AGV got it. In twin mode the AGV also
  really pings: the HC-SR04 rays hit the 16 x 13 cm bodies of the other AGVs.
* **Deadlock / livelock**: deadlock = cycle in the wait-for graph, or waiting for an AGV that is
  parked for good; stall = an AGV denied or held for 4 steps; livelock = the same fleet state seen
  4 times with work left. Recovery ladder: (1) coordinated replanning, (2) new random priority
  order, (3) CBS, (4) A* in the joint state space of all AGVs (`plan_joint`), which finds shuffles
  like "leave your own goal so the other one can get out of the dead end". After 5 recoveries in a
  row without progress the run ends with status DEADLOCK.
* **Beliefs**: `shared` = one common obstacle map; `private` = every AGV only knows what its own
  sonar saw. Obstacles are static and unknown; shelves / walls can be given as known.
* **Task layer** (`fleet_tasks.py`): jobs pickup -> drop-off released over time; states WAITING,
  QUEUED, ASSIGNED, CARRYING, DONE, FAILED; 1 step to load and to unload; allocation `greedy`
  (oldest job takes the nearest free AGV) or `hungarian` (optimal matching of the free AGVs to the
  oldest jobs, own implementation, checked against brute force and scipy). When all jobs are done
  the AGVs drive home.
* **Twin mode** (`fleet_twin.py`): every AGV is the unchanged Twin + NodeLayer stack in its own
  thread; the threads take turns, one 10 ms tick each, so runs are deterministic. A body-vs-body
  check runs on every tick. Needs at least 2 rows and 2 columns (a single line has no crossings
  for the junction detector).

### Fleet UI (`fleet_ui.py`)

1-6 = preset (head-on, crossing, swap, corridor, blocked goal, small warehouse), K = planner,
B = shared / private beliefs, A = allocation, M = grid / twins, `-` `=` = number of AGVs, N = seed,
SHIFT+0..3 = sensor noise (twin), H = heatmap, P = paths, T = hidden obstacles, SPACE, R, arrows
left / right = fleet step, up / down = speed, S = screenshot, V = MP4, G = GIF, F1 = help.
Orange tiles = heatmap of the reserved steps per node (number in the corner); dashed lines = the
reserved path of each AGV; the reservation table shows the node of every AGV for the next 8 steps;
timeline marks: blue = replan, orange = obstacle found, red triangle = deadlock recovered.

### Fleet results (simulation; `results/fleet.md`, 100 seeds per grid row, 2360 runs, 0 collisions)

1. **Zero collisions** in every run: 1000 random stress scenarios (2-6 AGVs, grids 3x3 to 8x8, all
   planners, both belief modes, missions and jobs), 60 random twin scenarios, and the whole study.
   In the stress set 939 end OK, 44 PARTIAL (a goal or station is walled in), 17 DEADLOCK (the
   planner gave up; mostly 5-6 AGVs on tiny grids, some of them cannot be solved at all).
2. **Throughput in the small warehouse** (12 jobs): 2.48 jobs/min with 2 AGVs, 3.89 with 4, 4.86 with
   6 (prioritized). The mean wait falls from 117 s to 39 s. Doubling 2 -> 4 AGVs gives +57 %,
   not +100 %: the AGVs share the same aisles.
3. **CBS vs prioritized**: CBS is 2-5 % better (4.10 vs 3.89 jobs/min with 4 AGVs) but needs about
   3x the planning time. **No coordination** costs 4-9 % throughput and needs 4-8 deadlock
   recoveries per run, but still finishes every job without a collision.
4. **Hungarian vs greedy**: no measurable difference here (3.89 vs 3.89 jobs/min). Jobs arrive one
   by one, so there is rarely more than one free AGV and one waiting job to match.
5. **Private beliefs** cost about 3 % (3.79 vs 3.89 jobs/min, 4 AGVs): every AGV has to find the
   same box itself.
6. **Twin check**: the warehouse on digital twins gives the same throughput as grid mode within 3 %
   (3.93 vs 3.89 with 4 AGVs). With the assumed noise level 1, 4 of 30 runs ended PARTIAL (1 to 4 jobs
   not done); each of them had a sonar phantom in its obstacle map.
7. CBS equals the exact joint-space optimum on 60 random small instances (tested).

### What can NOT run on the single real robot

* Everything that needs a second body: reservations between AGVs, CBS, prioritized planning,
  deadlock recovery, job allocation, shared beliefs, the fleet dashboard. These stay simulation.
* The fleet layer assumes a central computer that knows every AGV's node and sends "go to this
  neighbour now". The ESP32 has no radio link in this project, so there is no
  such channel, and the robot has no synchronised step clock.
* "The sonar sees another AGV" is only modelled (flat 16 x 13 cm box, +-15 deg cone). It was never
  measured against a real second robot; two real HC-SR04 could also disturb each other.
* What the real robot CAN show from the fleet work: a single mission of the fleet plan. Any one AGV's path
  is a list of nodes; `grid_nav.path_to_commands` turns it into F/L/R/U, and a parked box stands in
  for "another AGV on the next node" (the robot then waits or replans, as `grid_nav.navigate`
  already does). The pickup -> drop-off job of ONE AGV is two `navigate()` calls in a row.
