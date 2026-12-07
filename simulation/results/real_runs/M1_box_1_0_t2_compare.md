# Real run vs twin prediction: M1_box_1_0_t2

* mission: start 0,0 facing S, goal 2,2, grid 3x3
* twin layout: 1,0
* real: ARRIVED, LFFRFF, 8.76 s
* twin: ARRIVED, LFFRFF, 8.44 s
* **NO DIVERGENCE: 11 actions identical, both end ARRIVED**

| # | real | twin | real s | twin s | diff s | note |
|---|---|---|---|---|---|---|
| 1 | sonar 1,0 BLOCKED 19.2 cm | sonar 1,0 BLOCKED 19.6 cm | 0.13 | 0.12 | +0.01 |  |
| 2 | L -> 0,0 E | L -> 0,0 E | 0.95 | 0.82 | +0.13 |  |
| 3 | sonar 0,1 clear 92.5 cm | sonar 0,1 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 4 | F -> 0,1 E | F -> 0,1 E | 1.61 | 1.56 | +0.05 |  |
| 5 | sonar 0,2 clear 86.6 cm | sonar 0,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 6 | F -> 0,2 E | F -> 0,2 E | 1.58 | 1.59 | -0.01 |  |
| 7 | R -> 0,2 S | R -> 0,2 S | 0.86 | 0.78 | +0.08 |  |
| 8 | sonar 1,2 clear 93.8 cm | sonar 1,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 9 | F -> 1,2 S | F -> 1,2 S | 1.54 | 1.56 | -0.02 |  |
| 10 | sonar 2,2 clear 65.1 cm | sonar 2,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 11 | F -> 2,2 S | F -> 2,2 S | 1.60 | 1.53 | +0.08 |  |

Timing over the 11 matched actions:

| action | n | real mean s | twin mean s | real / twin |
|---|---|---|---|---|
| F | 4 | 1.59 | 1.56 | 1.02 |
| L | 1 | 0.95 | 0.82 | 1.15 |
| R | 1 | 0.86 | 0.78 | 1.10 |
| SONAR | 5 | 0.12 | 0.12 | 1.02 |
| total | 11 | 8.76 | 8.44 | 1.04 |
