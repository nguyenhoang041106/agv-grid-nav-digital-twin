# Fleet study

SIMULATION ONLY. Grid mode = perfect sonar, action times measured on the digital twin. Twin mode = continuous digital twins; noise 1 is the ASSUMED noise profile of agv_config.py, not a measurement of the real robot. 100 seeds per grid row. Total collisions over all 2360 runs: **0**.

Small warehouse = 7x9 grid, shelves known, 2 unknown boxes, 12 jobs (pickup west, drop-off east), one job released every 2 steps. Throughput = finished jobs per simulated minute until the last drop-off; wait = release until the load is on the AGV; makespan = until every AGV is back home. conflicts = conflicts found in the uncoordinated shortest paths, summed over all replans.

## 1. Fleet size and planner (small warehouse, Hungarian allocation, shared belief)

| AGVs | planner | OK % | jobs done % | jobs/min | wait s | makespan s | conflicts | replans | deadlocks recovered | planning ms | collisions |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2 | prioritized | 100.0 | 100.0 | 2.48 | 117.4 | 313.7 | 20.9 | 14.3 | 0.0 | 5.4 | 0 |
| 2 | cbs | 100.0 | 100.0 | 2.54 | 114.7 | 304.1 | 21.6 | 14.3 | 0.0 | 6.0 | 0 |
| 2 | independent | 100.0 | 100.0 | 2.38 | 123.7 | 325.9 | 31.5 | 18.6 | 4.3 | 2.7 | 0 |
| 3 | prioritized | 100.0 | 100.0 | 3.25 | 80.4 | 247.2 | 79.2 | 14.2 | 0.0 | 18.8 | 0 |
| 3 | cbs | 100.0 | 100.0 | 3.39 | 77.7 | 233.9 | 81.2 | 14.1 | 0.0 | 92.4 | 0 |
| 3 | independent | 100.0 | 100.0 | 3.03 | 88.6 | 263.5 | 125.5 | 20.5 | 6.6 | 4.6 | 0 |
| 4 | prioritized | 100.0 | 100.0 | 3.89 | 58.9 | 214.5 | 166.9 | 14.1 | 0.1 | 197.8 | 0 |
| 4 | cbs | 100.0 | 100.0 | 4.10 | 56.4 | 201.5 | 167.1 | 14.2 | 0.1 | 606.8 | 0 |
| 4 | independent | 100.0 | 100.0 | 3.56 | 67.8 | 232.4 | 275.9 | 21.0 | 7.3 | 195.0 | 0 |
| 5 | prioritized | 100.0 | 100.0 | 4.36 | 48.3 | 197.2 | 276.8 | 14.1 | 0.1 | 157.0 | 0 |
| 5 | independent | 100.0 | 100.0 | 3.95 | 57.7 | 215.0 | 476.4 | 20.9 | 7.3 | 247.3 | 0 |
| 6 | prioritized | 100.0 | 100.0 | 4.86 | 38.9 | 183.5 | 404.1 | 14.1 | 0.2 | 506.6 | 0 |
| 6 | independent | 100.0 | 100.0 | 4.40 | 47.3 | 199.6 | 703.0 | 21.2 | 7.8 | 706.3 | 0 |

## 2. Greedy-nearest allocation (prioritized planner; compare with the Hungarian rows above)

| AGVs | allocation | OK % | jobs/min | wait s | makespan s | collisions |
|---|---|---|---|---|---|---|
| 2 | greedy | 100.0 | 2.48 | 117.4 | 313.8 | 0 |
| 4 | greedy | 100.0 | 3.89 | 59.0 | 214.3 | 0 |
| 6 | greedy | 100.0 | 4.86 | 38.9 | 183.4 | 0 |

## 3. Private belief maps (4 AGVs, prioritized; compare with the shared row above)

| AGVs | belief | OK % | jobs/min | wait s | makespan s | replans | collisions |
|---|---|---|---|---|---|---|---|
| 4 | private | 100.0 | 3.79 | 61.4 | 220.5 | 17.2 | 0 |

## 4. Random missions, up to 4 AGVs on grids up to 6x6, up to 25 % obstacles

| planner | belief | OK % | PARTIAL % (a goal is walled in) | DEADLOCK % (gave up) | steps | deadlocks recovered | rescues | collisions |
|---|---|---|---|---|---|---|---|---|
| prioritized | shared | 100.0 | 0.0 | 0.0 | 5.6 | 0.0 | 0.0 | 0 |
| prioritized | private | 100.0 | 0.0 | 0.0 | 6.0 | 0.0 | 0.0 | 0 |
| cbs | shared | 100.0 | 0.0 | 0.0 | 5.7 | 0.0 | 0.0 | 0 |
| cbs | private | 100.0 | 0.0 | 0.0 | 6.0 | 0.0 | 0.0 | 0 |
| independent | shared | 100.0 | 0.0 | 0.0 | 6.8 | 0.7 | 0.0 | 0 |
| independent | private | 100.0 | 0.0 | 0.0 | 7.2 | 0.7 | 0.0 | 0 |

## 5. The same warehouse on continuous digital twins (prioritized, fewer seeds)

| AGVs | noise level | runs | OK % | LOST / WRONG_NODE / COLLISION % | jobs done % | jobs/min | makespan s | AGV seen on sonar | collisions (grid + body) |
|---|---|---|---|---|---|---|---|---|---|
| 2 | 0 | 10 | 100.0 | 0.0 | 100.0 | 2.56 | 305.7 | 0.0 | 0 |
| 2 | 1 | 10 | 90.0 | 0.0 | 98.3 | 2.56 | 300.8 | 0.0 | 0 |
| 4 | 0 | 10 | 100.0 | 0.0 | 100.0 | 3.93 | 213.8 | 0.0 | 0 |
| 4 | 1 | 10 | 100.0 | 0.0 | 100.0 | 3.85 | 217.2 | 0.0 | 0 |
| 6 | 0 | 10 | 100.0 | 0.0 | 100.0 | 4.93 | 179.4 | 0.0 | 0 |
| 6 | 1 | 10 | 100.0 | 0.0 | 100.0 | 4.95 | 178.4 | 0.0 | 0 |

Charts: `chart_fleet_throughput.png`, `chart_fleet_wait.png` (redraw with `python simulation/fleet_experiments.py --charts`). Run time 238 s.
