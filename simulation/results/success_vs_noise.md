# Mission success rate vs noise (digital twin, 3x3 grid)

Level 1 = realistic profile: ir_flip=0.005, sonar_sigma_cm=0.5, sonar_false_pos=0.02, sonar_miss=0.02, wheel_slip=0.03, wheel_imbalance=0.03, turn_error=0.05. Level k multiplies every value by k.

### All noise sources together

| noise level | success % | arrived | correct no-path | false no-path | crash | lost | wrong node | mean time (s) |
|---|---|---|---|---|---|---|---|---|
| 0 | **100.0** | 740 | 260 | 0 | 0 | 0 | 0 | 8.7 |
| 0.5 | **100.0** | 740 | 260 | 0 | 0 | 0 | 0 | 8.7 |
| 1 | **99.4** | 736 | 258 | 3 | 3 | 0 | 0 | 8.6 |
| 2 | **99.7** | 739 | 258 | 1 | 2 | 0 | 0 | 8.5 |
| 3 | **97.3** | 720 | 253 | 16 | 9 | 1 | 1 | 8.4 |
| 4 | **93.1** | 688 | 243 | 37 | 26 | 3 | 3 | 8.3 |
| 6 | **81.9** | 604 | 215 | 44 | 69 | 57 | 11 | 8.1 |

(1000 missions per row)

### One source at a time (4x realistic)

| source | success % | arrived | correct no-path | false no-path | crash | lost | wrong node | mean time (s) |
|---|---|---|---|---|---|---|---|---|
| ir_flip = 0.02 | **99.6** | 737 | 259 | 0 | 1 | 0 | 3 | 8.6 |
| sonar_sigma_cm = 2 | **100.0** | 740 | 260 | 0 | 0 | 0 | 0 | 8.7 |
| sonar_false_pos = 0.08 | **97.1** | 711 | 260 | 29 | 0 | 0 | 0 | 8.7 |
| sonar_miss = 0.08 | **98.3** | 734 | 249 | 0 | 17 | 0 | 0 | 8.7 |
| wheel_slip = 0.12 | **100.0** | 740 | 260 | 0 | 0 | 0 | 0 | 8.7 |
| wheel_imbalance = 0.12 | **99.7** | 739 | 258 | 0 | 3 | 0 | 0 | 8.4 |
| turn_error = 0.2 | **99.7** | 738 | 259 | 0 | 1 | 2 | 0 | 8.8 |

(1000 missions per row)

### Junction rule at noise level 1

| junction rule | success % | arrived | correct no-path | false no-path | crash | lost | wrong node | mean time (s) |
|---|---|---|---|---|---|---|---|---|
| >= 3 sensors | **6.7** | 0 | 67 | 48 | 27 | 9 | 849 | - |
| >= 4 sensors | **99.4** | 736 | 258 | 3 | 3 | 0 | 0 | 8.6 |
| >= 5 sensors | **6.8** | 0 | 68 | 69 | 466 | 29 | 368 | - |

(1000 missions per row)
