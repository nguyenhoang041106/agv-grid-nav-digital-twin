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

## Limits, stated plainly

- The "17 of 17" comparison means the same actions and the same final result, on a 3x3 grid, with the twin told where the boxes are and given no noise. It does not mean the same trajectory: the robot's log has no position data.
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

**What makes it a digital twin and not just a simulation?** It runs the same control code and is checked against logs from the physical robot. With USB it can also mirror the robot live (`real_ui.py --port`).

**How do several robots avoid collisions?** Each plan reserves (node, time) slots, a node must be empty for a full step before another robot enters, and a safety check refuses any hop into an occupied node.
