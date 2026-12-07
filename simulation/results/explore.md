# Exploration mode: map everything, return, then run the optimal route

SIMULATION ONLY. direct = TIME planner with unknown obstacles. explore = sense all reachable nodes and drive back to the start. run = time-optimal route on the finished map without sonar checks. break-even runs = how many later runs it takes before mapping pays off. Means over missions where both arrive; 1000 seeds per row. Twin rows: no noise.

| mode | grid | map | n arrived | explore success pct | direct s | explore s | run s | explore plus run s | total vs direct | run vs direct | break even runs | direct moves | explore moves |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| grid | 3x3 | random 20% | 700 | 100.0 | 10.1 | 19.9 | 8.60 | 28.5 | 2.82 | 0.85 | 13.4 | 4.65 | 11.8 |
| grid | 5x5 | random 20% | 692 | 100.0 | 20.4 | 57.7 | 15.5 | 73.2 | 3.58 | 0.76 | 11.7 | 9.80 | 31.7 |
| grid | 5x5 | rooms | 1000 | 100.0 | 18.1 | 51.8 | 15.1 | 66.9 | 3.69 | 0.84 | 17.3 | 8.97 | 28.3 |
| grid | 8x8 | random 20% | 668 | 100.0 | 35.4 | 146.1 | 25.8 | 171.8 | 4.86 | 0.73 | 15.2 | 17.3 | 74.2 |
| grid | 8x8 | rooms | 1000 | 100.0 | 35.3 | 140.2 | 25.0 | 165.2 | 4.69 | 0.71 | 13.7 | 17.4 | 71.5 |
| grid | 12x12 | random 20% | 682 | 100.0 | 56.5 | 322.1 | 39.5 | 361.6 | 6.40 | 0.70 | 18.9 | 27.8 | 154.1 |
| grid | 12x12 | rooms | 1000 | 100.0 | 56.8 | 312.1 | 38.9 | 351.0 | 6.18 | 0.69 | 17.5 | 27.8 | 145.9 |
| twin | 3x3 | random 20% | 700 | 100.0 | 9.95 | 19.7 | 8.43 | 28.1 | 2.82 | 0.85 | 12.9 | 4.65 | 11.8 |
| twin | 5x5 | random 20% | 692 | 100.0 | 20.2 | 57.2 | 15.3 | 72.4 | 3.59 | 0.76 | 11.6 | 9.80 | 31.7 |
