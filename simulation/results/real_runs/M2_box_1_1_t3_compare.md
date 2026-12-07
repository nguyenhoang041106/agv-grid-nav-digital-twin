# Real run vs twin prediction: M2_box_1_1_t3

* mission: start 0,0 facing S, goal 2,2, grid 3x3
* twin layout: 1,1
* real: ARRIVED, FFLFF, 7.47 s
* twin: ARRIVED, FFLFF, 7.49 s
* **NO DIVERGENCE: 9 actions identical, both end ARRIVED**

| # | real | twin | real s | twin s | diff s | note |
|---|---|---|---|---|---|---|
| 1 | sonar 1,0 clear 80.9 cm | sonar 1,0 clear no echo | 0.14 | 0.12 | +0.02 |  |
| 2 | F -> 1,0 S | F -> 1,0 S | 1.50 | 1.60 | -0.10 |  |
| 3 | sonar 2,0 clear 57.9 cm | sonar 2,0 clear no echo | 0.12 | 0.12 | -0.00 |  |
| 4 | F -> 2,0 S | F -> 2,0 S | 1.52 | 1.56 | -0.03 |  |
| 5 | L -> 2,0 E | L -> 2,0 E | 0.86 | 0.78 | +0.08 |  |
| 6 | sonar 2,1 clear 111.6 cm | sonar 2,1 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 7 | F -> 2,1 E | F -> 2,1 E | 1.55 | 1.57 | -0.02 |  |
| 8 | sonar 2,2 clear 57.0 cm | sonar 2,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 9 | F -> 2,2 E | F -> 2,2 E | 1.53 | 1.50 | +0.03 |  |

Timing over the 9 matched actions:

| action | n | real mean s | twin mean s | real / twin |
|---|---|---|---|---|
| F | 4 | 1.53 | 1.56 | 0.98 |
| L | 1 | 0.86 | 0.78 | 1.10 |
| SONAR | 4 | 0.12 | 0.12 | 1.04 |
| total | 9 | 7.47 | 7.49 | 1.00 |
