# Real run vs twin prediction: M1_box_1_0_t1

* mission: start 0,0 facing S, goal 2,2, grid 3x3
* twin layout: 1,0
* real: ARRIVED, LFFRFF, 8.71 s
* twin: ARRIVED, LFFRFF, 8.44 s
* **NO DIVERGENCE: 11 actions identical, both end ARRIVED**

| # | real | twin | real s | twin s | diff s | note |
|---|---|---|---|---|---|---|
| 1 | sonar 1,0 BLOCKED 19.5 cm | sonar 1,0 BLOCKED 19.6 cm | 0.13 | 0.12 | +0.01 |  |
| 2 | L -> 0,0 E | L -> 0,0 E | 0.90 | 0.82 | +0.08 |  |
| 3 | sonar 0,1 clear 93.7 cm | sonar 0,1 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 4 | F -> 0,1 E | F -> 0,1 E | 1.62 | 1.56 | +0.06 |  |
| 5 | sonar 0,2 clear 84.9 cm | sonar 0,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 6 | F -> 0,2 E | F -> 0,2 E | 1.60 | 1.59 | +0.01 |  |
| 7 | R -> 0,2 S | R -> 0,2 S | 0.85 | 0.78 | +0.07 |  |
| 8 | sonar 1,2 clear 92.8 cm | sonar 1,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 9 | F -> 1,2 S | F -> 1,2 S | 1.52 | 1.56 | -0.04 |  |
| 10 | sonar 2,2 clear 65.5 cm | sonar 2,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 11 | F -> 2,2 S | F -> 2,2 S | 1.61 | 1.53 | +0.08 |  |

Timing over the 11 matched actions:

| action | n | real mean s | twin mean s | real / twin |
|---|---|---|---|---|
| F | 4 | 1.59 | 1.56 | 1.02 |
| L | 1 | 0.90 | 0.82 | 1.09 |
| R | 1 | 0.85 | 0.78 | 1.08 |
| SONAR | 5 | 0.12 | 0.12 | 1.03 |
| total | 11 | 8.71 | 8.44 | 1.03 |
