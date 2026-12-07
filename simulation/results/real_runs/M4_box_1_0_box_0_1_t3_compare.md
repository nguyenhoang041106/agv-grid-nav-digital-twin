# Real run vs twin prediction: M4_box_1_0_box_0_1_t3

* mission: start 0,0 facing S, goal 2,2, grid 3x3
* twin layout: 0,1, 1,0
* real: NO_PATH, L, 1.16 s
* twin: NO_PATH, L, 1.06 s
* **NO DIVERGENCE: 3 actions identical, both end NO_PATH**

| # | real | twin | real s | twin s | diff s | note |
|---|---|---|---|---|---|---|
| 1 | sonar 1,0 BLOCKED 18.6 cm | sonar 1,0 BLOCKED 19.6 cm | 0.13 | 0.12 | +0.01 |  |
| 2 | L -> 0,0 E | L -> 0,0 E | 0.91 | 0.82 | +0.09 |  |
| 3 | sonar 0,1 BLOCKED 20.2 cm | sonar 0,1 BLOCKED 19.6 cm | 0.12 | 0.12 | -0.00 |  |

Timing over the 3 matched actions:

| action | n | real mean s | twin mean s | real / twin |
|---|---|---|---|---|
| L | 1 | 0.91 | 0.82 | 1.10 |
| SONAR | 2 | 0.13 | 0.12 | 1.05 |
| total | 3 | 1.16 | 1.06 | 1.09 |
