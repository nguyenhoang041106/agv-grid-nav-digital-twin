# Dynamic world: obstacles move, appear and disappear between hops

SIMULATION ONLY. 20 % obstacles, goal never blocked, no sonar noise. walkers = half of the obstacles wander (50 % per tick); appear/disappear = 50 % per tick that one obstacle vanishes or comes back. 1000 seeds per row. success = arrived, or NO_PATH while the goal really is cut off at the end.

| mode | grid | world | navigator | success pct | arrived pct | false nopath pct | crash pct | moves | time s | sonar checks |
|---|---|---|---|---|---|---|---|---|---|---|
| grid | 5x5 | walkers | grid_nav.navigate (unchanged) | 88.7 | 79.9 | 11.3 | 0.00 | 9.45 | 19.4 | 10.8 |
| grid | 5x5 | walkers | grid_nav + proposed retry diff (3) | 99.4 | 95.3 | 0.60 | 0.00 | 10.2 | 21.7 | 12.9 |
| grid | 5x5 | walkers | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.8 | 95.9 | 0.20 | 0.00 | 10.3 | 21.9 | 15.0 |
| grid | 5x5 | appear/disappear | grid_nav.navigate (unchanged) | 97.5 | 92.8 | 2.50 | 0.00 | 9.14 | 18.4 | 10.2 |
| grid | 5x5 | appear/disappear | grid_nav + proposed retry diff (3) | 99.5 | 97.6 | 0.50 | 0.00 | 9.23 | 18.8 | 10.8 |
| grid | 5x5 | appear/disappear | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.6 | 97.8 | 0.40 | 0.00 | 9.24 | 18.8 | 10.9 |
| grid | 5x5 | both | grid_nav.navigate (unchanged) | 91.4 | 88.0 | 8.60 | 0.00 | 8.96 | 17.9 | 10.0 |
| grid | 5x5 | both | grid_nav + proposed retry diff (3) | 99.5 | 99.2 | 0.50 | 0.00 | 9.28 | 18.9 | 11.0 |
| grid | 5x5 | both | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.7 | 99.4 | 0.30 | 0.00 | 9.31 | 19.0 | 11.1 |
| grid | 8x8 | walkers | grid_nav.navigate (unchanged) | 86.3 | 78.1 | 13.7 | 0.00 | 17.3 | 35.3 | 19.8 |
| grid | 8x8 | walkers | grid_nav + proposed retry diff (3) | 99.5 | 96.0 | 0.50 | 0.00 | 18.7 | 39.3 | 23.5 |
| grid | 8x8 | walkers | navigate_plus (D* Lite, expiry 45 s, patience 3) | 100.0 | 97.2 | 0.00 | 0.00 | 19.1 | 40.2 | 30.8 |
| grid | 8x8 | appear/disappear | grid_nav.navigate (unchanged) | 98.1 | 89.9 | 1.90 | 0.00 | 16.5 | 33.1 | 18.6 |
| grid | 8x8 | appear/disappear | grid_nav + proposed retry diff (3) | 99.2 | 94.3 | 0.80 | 0.00 | 16.9 | 34.2 | 20.0 |
| grid | 8x8 | appear/disappear | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.5 | 95.2 | 0.50 | 0.00 | 17.1 | 34.9 | 20.3 |
| grid | 8x8 | both | grid_nav.navigate (unchanged) | 88.1 | 83.6 | 11.9 | 0.00 | 16.5 | 33.0 | 18.6 |
| grid | 8x8 | both | grid_nav + proposed retry diff (3) | 99.4 | 98.5 | 0.60 | 0.00 | 17.3 | 35.3 | 20.9 |
| grid | 8x8 | both | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.9 | 99.1 | 0.10 | 0.00 | 17.4 | 35.5 | 21.0 |
| grid | 12x12 | walkers | grid_nav.navigate (unchanged) | 86.3 | 77.0 | 13.7 | 0.00 | 27.8 | 56.4 | 32.0 |
| grid | 12x12 | walkers | grid_nav + proposed retry diff (3) | 99.3 | 96.2 | 0.70 | 0.00 | 29.7 | 61.8 | 37.5 |
| grid | 12x12 | walkers | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.5 | 97.1 | 0.50 | 0.00 | 30.2 | 63.2 | 58.7 |
| grid | 12x12 | appear/disappear | grid_nav.navigate (unchanged) | 98.5 | 88.0 | 1.50 | 0.00 | 26.8 | 53.8 | 30.2 |
| grid | 12x12 | appear/disappear | grid_nav + proposed retry diff (3) | 99.6 | 91.1 | 0.40 | 0.00 | 27.1 | 54.7 | 32.1 |
| grid | 12x12 | appear/disappear | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.9 | 94.6 | 0.10 | 0.00 | 28.4 | 58.4 | 34.4 |
| grid | 12x12 | both | grid_nav.navigate (unchanged) | 88.2 | 81.6 | 11.8 | 0.00 | 26.9 | 54.1 | 30.6 |
| grid | 12x12 | both | grid_nav + proposed retry diff (3) | 99.6 | 98.3 | 0.40 | 0.00 | 28.1 | 57.4 | 34.3 |
| grid | 12x12 | both | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.9 | 98.7 | 0.10 | 0.00 | 28.1 | 57.5 | 34.3 |
| twin | 5x5 | walkers | grid_nav.navigate (unchanged) | 88.7 | 79.9 | 11.3 | 0.00 | 9.45 | 19.2 | 10.8 |
| twin | 5x5 | walkers | grid_nav + proposed retry diff (3) | 99.4 | 95.3 | 0.60 | 0.00 | 10.2 | 21.4 | 12.9 |
| twin | 5x5 | walkers | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.8 | 95.9 | 0.20 | 0.00 | 10.3 | 21.7 | 15.0 |
| twin | 5x5 | appear/disappear | grid_nav.navigate (unchanged) | 97.5 | 92.8 | 2.50 | 0.00 | 9.14 | 18.2 | 10.2 |
| twin | 5x5 | appear/disappear | grid_nav + proposed retry diff (3) | 99.5 | 97.6 | 0.50 | 0.00 | 9.23 | 18.5 | 10.8 |
| twin | 5x5 | appear/disappear | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.6 | 97.8 | 0.40 | 0.00 | 9.24 | 18.6 | 10.9 |
| twin | 5x5 | both | grid_nav.navigate (unchanged) | 91.4 | 88.0 | 8.60 | 0.00 | 8.96 | 17.7 | 10.0 |
| twin | 5x5 | both | grid_nav + proposed retry diff (3) | 99.5 | 99.2 | 0.50 | 0.00 | 9.28 | 18.7 | 11.0 |
| twin | 5x5 | both | navigate_plus (D* Lite, expiry 45 s, patience 3) | 99.7 | 99.4 | 0.30 | 0.00 | 9.31 | 18.7 | 11.1 |
