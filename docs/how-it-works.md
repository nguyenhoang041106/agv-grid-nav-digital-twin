# How it works, and questions to expect

## The layers

| Layer | File | What it does |
|---|---|---|
| Plan | `grid_nav.py` | Breadth-first search on the grid, then turns the path into `F`, `L`, `R`, `U` |
| Act | `simulation/node_layer.py` | Turns one command into sensor-driven motion: follow the line, detect the node, creep, turn |
| Body | `simulation/twin.py` or `simulation/robot_main.py` | Simulated physics, or the ESP32 pins. Both offer the same few functions |
| Web | `web/bridge.py`, `web/*.js` | The bridge returns JSON; JavaScript draws it |

The planner never touches a pin and the hardware code never plans. That split is why one planner runs on the robot, on a PC and in a browser.

## One decision, step by step

1. At a node, search for the shortest path that avoids every node known to be blocked.
2. Turn towards the next node.
3. Ping the sonar three times and take the median. At 27 cm or less, the node is blocked.
4. Blocked: remember it and plan again. Clear: drive to it.
5. Stop on arrival, or when no path is left.

## The web demo

- Pyodide is CPython compiled to WebAssembly. It runs in a Web Worker so the animation does not stall while it loads.
- The site serves its own copy of Pyodide, so it depends on no third-party server.
- A recording made at build time plays while Python loads.
- `web/build.py` copies the Python files into the site. There is no second copy in the repository.

## Measuring the path from video

The robot's log records actions and times but not position, so position is measured from videos of the real runs (`simulation/video/`). The videos themselves are not in the repository.

1. **Camera.** The nine tape crossings and the lens distortion are fitted in each video, which gives the mapping from a pixel to a point on the floor. The crossings are not forced into a perfect square: the taped grid is up to 1.4 cm off one.
2. **Robot.** A simple 3D model of the robot is placed on the floor, projected into the frame and moved until its outline and coloured parts match. This avoids tracking a point high above the floor and reading its shadow position as the robot's.
3. **Path.** Several candidate poses are kept per frame and the one consistent sequence is chosen, so a single look-alike frame cannot flip the heading.
4. **Comparison.** The twin is given the same box layout or test commands, without noise. No twin parameter was changed.

The reference point is the middle of the drive axle. **Cross-track** error is the distance from a measured point to the twin's path, whatever the time. **Same-time** error is the distance between robot and twin at the same moment after motion starts.

| Result | cm |
|---|---|
| Cross-track, 14 driving runs, RMS / mean / worst | 1.31 / 1.04 / 3.17 |
| Same, with the measured grid stretched back to a perfect square | 1.05 / 0.85 / 2.75 |
| End position, missions that drive | 1.6 to 2.9 |
| Same mission filmed three times, difference between takes (RMS) | 0.30 to 0.87 |
| Tracking error, 60 hand-marked points, RMS / worst | 0.42 / 0.93 |

The full per-run table, plots and caveats are in [`simulation/results/video_compare/`](../simulation/results/video_compare/).

### What the video showed that the logs did not

In test T4 (`L R U U` on the centre crossing) the first turn-around stopped at about 119 degrees instead of 180 in both takes, so the robot ended facing about west instead of south. The twin turned 187 degrees. The robot's log reports the turn as done.

Likely cause, inferred from the video and `node_layer._turn`, not yet tested on the robot: a turn is a timed blind spin for all but the last 30 degrees, then a slow search for the line. For `U` the blind part is 150 degrees at an assumed 225 deg/s, or 0.67 s. In the video the robot had turned only about 93 to 99 degrees by then in the failed turn, so it was still at the first side line of the crossing and accepted it. In the second `U`, which worked, it had already turned 105 to 112 degrees. The twin turns faster: it has turned about 142 degrees when its search starts.

## Limits, stated plainly

- The "17 of 17" comparison means the same actions and the same final result, on a 3x3 grid, with the twin told where the boxes are and given no noise. It does not mean the same trajectory; for that see the video measurement above.
- Matching actions can hide a wrong heading, as T4 shows.
- The video measurement covers one floor, one grid and one battery session. It is one camera: the parts of the robot it cannot see are filled in by the 3D model.
- The hand-marked points were read by eye by the same party that wrote the tracker, so they are not an independent check.
- Turn-only runs (M4, T4) have no path to compare, only turn angles and end position.
- Sonar readings differ on clear nodes, because the twin models only the boxes.
- The twin assumes 5 cm tape; the real tape is 4.5 cm. Its sonar cone and motor lag are assumptions, not measurements.
- The Fleet tab is grid-level: perfect sonar and fixed action times. The physics fleet needs threads and runs only on the desktop.
- Noise levels are estimates of a lab floor, not measured.

## Questions to expect

Answer each one out loud before an interview. The notes are a starting point.

**Why breadth-first search and not A\*?** Every edge costs the same and the grid is tiny, so BFS already gives a shortest path, with code short enough for MicroPython. It minimises hops, not time: turns are not counted.

**Why a PD controller, with no I term?** The line position error is re-read every 10 ms and a steady offset does no harm here. P steers towards the line, D damps the oscillation.

**How does it know it reached a node without encoders?** The sensor bar sees the crossing tape (4 or more sensors, or 3 including an outer one), then the robot drives a timed distance so the axle lands on the node.

**What is the weakest part of that?** Time-based motion depends on battery voltage and floor friction.

**What did the real robot teach you that the simulator did not?** Coasting turned it 20 to 25 degrees too far, fixed with the motor driver's short brake. On the real tape a corner lit only 3 sensors, so the junction rule had to change.

**How close is the twin to the real robot?** About 1.3 cm RMS sideways over 14 filmed driving runs, worst 3.2 cm, measured with a tracker that is itself good to about 0.4 cm RMS. Turns are the weak point: the real robot often turns further or, in one case, far less than the twin.

**What makes it a digital twin and not just a simulation?** It runs the same control code and is checked against logs and videos of the physical robot. With USB it can also mirror the robot live (`real_ui.py --port`).

**How do several robots avoid collisions?** Each plan reserves (node, time) slots, a node must be empty for a full step before another robot enters, and a safety check refuses any hop into an occupied node.
