# Real run vs twin prediction

* mission: start 0,0 facing S, goal 2,2, grid 3x3
* twin layout: 1,1
* real: ARRIVED, FFLFF, 7.17 s
* twin: ARRIVED, FFLFF, 7.49 s
* **NO DIVERGENCE: 9 actions identical, both end ARRIVED**

| # | real | twin | real s | twin s | diff s | note |
|---|---|---|---|---|---|---|
| 1 | sonar 1,0 clear 87.5 cm | sonar 1,0 clear no echo | 0.14 | 0.12 | +0.02 |  |
| 2 | F -> 1,0 S | F -> 1,0 S | 1.48 | 1.60 | -0.12 |  |
| 3 | sonar 2,0 clear 58.7 cm | sonar 2,0 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 4 | F -> 2,0 S | F -> 2,0 S | 1.40 | 1.56 | -0.16 |  |
| 5 | L -> 2,0 E | L -> 2,0 E | 0.78 | 0.78 | -0.00 |  |
| 6 | sonar 2,1 clear 110.3 cm | sonar 2,1 clear no echo | 0.18 | 0.12 | +0.06 |  |
| 7 | F -> 2,1 E | F -> 2,1 E | 1.49 | 1.57 | -0.08 |  |
| 8 | sonar 2,2 clear 80.8 cm | sonar 2,2 clear no echo | 0.12 | 0.12 | +0.00 |  |
| 9 | F -> 2,2 E | F -> 2,2 E | 1.46 | 1.50 | -0.04 |  |

Timing over the 9 matched actions:

| action | n | real mean s | twin mean s | real / twin |
|---|---|---|---|---|
| F | 4 | 1.46 | 1.56 | 0.94 |
| L | 1 | 0.78 | 0.78 | 0.99 |
| SONAR | 4 | 0.14 | 0.12 | 1.17 |
| total | 9 | 7.17 | 7.49 | 0.96 |
