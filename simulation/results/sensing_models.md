# Belief models under sonar noise (twin, 3x3)

SIMULATION ONLY. Twin mode under the ASSUMED noise profile of agv_config.py (level 1 = estimate of a normal lab floor, not measured on the real robot). 1000 seeds per row, D* Lite planner through navigate_plus. One check = one blocked_ahead() = median of 3 pings.

| noise_level | belief_model | success pct | false nopath pct | crash pct | lost pct | sonar checks | time s |
|---|---|---|---|---|---|---|---|
| 1 | single check | 99.9 | 0.10 | 0.00 | 0.00 | 4.83 | 8.74 |
| 1 | 2-of-3 | 100.0 | 0.00 | 0.00 | 0.00 | 9.66 | 9.32 |
| 1 | log-odds | 99.9 | 0.10 | 0.00 | 0.00 | 4.83 | 8.74 |
| 1 | single + expiry 20 s + patience 2 | 99.4 | 0.00 | 0.60 | 0.00 | 12.9 | 8.74 |
| 1 | log-odds + half-life 20 s + patience 2 | 99.4 | 0.00 | 0.60 | 0.00 | 12.9 | 8.74 |
| 2 | single check | 99.2 | 0.30 | 0.50 | 0.00 | 4.81 | 8.61 |
| 2 | 2-of-3 | 99.9 | 0.00 | 0.00 | 0.10 | 9.67 | 9.21 |
| 2 | log-odds | 99.2 | 0.30 | 0.50 | 0.00 | 4.81 | 8.61 |
| 2 | single + expiry 20 s + patience 2 | 97.2 | 0.00 | 2.70 | 0.10 | 10.1 | 8.62 |
| 2 | log-odds + half-life 20 s + patience 2 | 97.3 | 0.00 | 2.60 | 0.10 | 10.2 | 8.62 |
| 4 | single check | 93.7 | 2.30 | 2.30 | 1.70 | 4.75 | 8.46 |
| 4 | 2-of-3 | 97.3 | 0.00 | 0.50 | 2.20 | 9.73 | 9.00 |
| 4 | log-odds | 95.0 | 0.30 | 2.50 | 2.20 | 5.73 | 8.46 |
| 4 | single + expiry 20 s + patience 2 | 92.1 | 0.00 | 5.50 | 2.40 | 6.65 | 8.56 |
| 4 | log-odds + half-life 20 s + patience 2 | 91.6 | 0.20 | 5.60 | 2.60 | 8.60 | 8.46 |
