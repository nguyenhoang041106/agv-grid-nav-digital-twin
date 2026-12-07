# Belief models under sonar noise (twin, 3x3)

SIMULATION ONLY. Twin mode under the ASSUMED noise profile of agv_config.py (level 1 = estimate of a normal lab floor, not measured on the real robot). 1000 seeds per row, D* Lite planner through navigate_plus. One check = one blocked_ahead() = median of 3 pings.

| noise_level | belief_model | success pct | false nopath pct | crash pct | lost pct | sonar checks | time s |
|---|---|---|---|---|---|---|---|
| 1 | single check | 99.9 | 0.10 | 0.00 | 0.00 | 4.83 | 8.74 |
| 1 | 2-of-3 | 100.0 | 0.00 | 0.00 | 0.00 | 9.66 | 9.32 |
| 1 | log-odds | 99.9 | 0.10 | 0.00 | 0.00 | 4.83 | 8.74 |
| 1 | single + expiry 20 s + patience 2 | 99.4 | 0.00 | 0.60 | 0.00 | 13.0 | 8.74 |
| 1 | log-odds + half-life 20 s + patience 2 | 99.4 | 0.00 | 0.60 | 0.00 | 13.0 | 8.74 |
| 2 | single check | 99.0 | 0.30 | 0.70 | 0.00 | 4.81 | 8.62 |
| 2 | 2-of-3 | 100.0 | 0.00 | 0.00 | 0.00 | 9.69 | 9.21 |
| 2 | log-odds | 99.0 | 0.30 | 0.70 | 0.00 | 4.81 | 8.62 |
| 2 | single + expiry 20 s + patience 2 | 97.4 | 0.00 | 2.60 | 0.00 | 10.9 | 8.62 |
| 2 | log-odds + half-life 20 s + patience 2 | 97.4 | 0.00 | 2.60 | 0.00 | 10.9 | 8.62 |
| 4 | single check | 95.0 | 2.10 | 1.90 | 1.00 | 4.77 | 8.50 |
| 4 | 2-of-3 | 98.5 | 0.10 | 0.30 | 1.10 | 9.76 | 9.03 |
| 4 | log-odds | 97.1 | 0.10 | 2.00 | 0.80 | 5.77 | 8.56 |
| 4 | single + expiry 20 s + patience 2 | 93.4 | 0.00 | 5.10 | 1.50 | 7.17 | 8.60 |
| 4 | log-odds + half-life 20 s + patience 2 | 93.6 | 0.00 | 4.70 | 1.70 | 8.98 | 8.56 |
