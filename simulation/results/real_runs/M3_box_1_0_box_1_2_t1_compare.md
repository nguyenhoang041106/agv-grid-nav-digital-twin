# Real run vs twin prediction: M3_box_1_0_box_1_2_t1

* mission: start 0,0 facing S, goal 2,2, grid 3x3
* twin layout: 1,0, 1,2
* real: ARRIVED, LFFRRFLFFLF, 14.56 s
* twin: ARRIVED, LFFRRFLFFLF, 14.36 s
* **NO DIVERGENCE: 19 actions identical, both end ARRIVED**

| # | real | twin | real s | twin s | diff s | note |
|---|---|---|---|---|---|---|
| 1 | sonar 1,0 BLOCKED 19.9 cm | sonar 1,0 BLOCKED 19.6 cm | 0.13 | 0.12 | +0.01 |  |
| 2 | L -> 0,0 E | L -> 0,0 E | 0.98 | 0.82 | +0.16 |  |
| 3 | sonar 0,1 clear 92.7 cm | sonar 0,1 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 4 | F -> 0,1 E | F -> 0,1 E | 1.67 | 1.56 | +0.10 |  |
| 5 | sonar 0,2 clear 89.2 cm | sonar 0,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 6 | F -> 0,2 E | F -> 0,2 E | 1.52 | 1.59 | -0.07 |  |
| 7 | R -> 0,2 S | R -> 0,2 S | 0.90 | 0.78 | +0.12 |  |
| 8 | sonar 1,2 BLOCKED 19.6 cm | sonar 1,2 BLOCKED 19.2 cm | 0.12 | 0.12 | +0.00 |  |
| 9 | R -> 0,2 W | R -> 0,2 W | 0.81 | 0.85 | -0.04 |  |
| 10 | sonar 0,1 clear 105.2 cm | sonar 0,1 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 11 | F -> 0,1 W | F -> 0,1 W | 1.57 | 1.53 | +0.04 |  |
| 12 | L -> 0,1 S | L -> 0,1 S | 0.81 | 0.79 | +0.02 |  |
| 13 | sonar 1,1 clear 92.1 cm | sonar 1,1 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 14 | F -> 1,1 S | F -> 1,1 S | 1.44 | 1.55 | -0.11 |  |
| 15 | sonar 2,1 clear 66.3 cm | sonar 2,1 clear no echo | 0.12 | 0.12 | -0.00 |  |
| 16 | F -> 2,1 S | F -> 2,1 S | 1.56 | 1.57 | -0.01 |  |
| 17 | L -> 2,1 E | L -> 2,1 E | 0.86 | 0.79 | +0.07 |  |
| 18 | sonar 2,2 clear 56.5 cm | sonar 2,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 19 | F -> 2,2 E | F -> 2,2 E | 1.47 | 1.57 | -0.10 |  |

Timing over the 19 matched actions:

| action | n | real mean s | twin mean s | real / twin |
|---|---|---|---|---|
| F | 6 | 1.54 | 1.56 | 0.99 |
| L | 3 | 0.88 | 0.80 | 1.10 |
| R | 2 | 0.85 | 0.81 | 1.04 |
| SONAR | 8 | 0.12 | 0.12 | 1.02 |
| total | 19 | 14.56 | 14.36 | 1.01 |
