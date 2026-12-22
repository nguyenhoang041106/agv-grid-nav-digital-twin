# Junction rule on a floor like the real one (twin experiment, Nov 18)

Question: why did the real robot miss corners, and does the new junction rule fix it
without changing the earlier simulation results?

Real floor: tape 4.5 cm, clean corners (no tape past the outer nodes). The real IR
sensors see this tape as about 4 cm wide (a centred straight line lights only 1-2 of the
5 sensors). The twin's default floor: tape 5.0 cm, 2.5 cm tape stubs past the outer nodes,
ideal point sensors.

Junction rules:
- old: node = at least 4 sensors on tape (JUNCTION_MIN_SENSORS = 4)
- new: old rule OR at least 3 sensors on tape with an OUTER sensor among them
  (JUNCTION_EDGE_MIN = 3)

Missions: random start, goal and start heading on the 3x3 grid, 0-2 unknown boxes;
150 missions at noise level 0, 300 at noise levels 1 and 2 (assumed noise profile).

| Floor in the twin | Noise | Old rule: correct | New rule: correct |
|---|---|---|---|
| tape 5.0 cm, stubs 2.5 cm (twin default) | 0 | 100.0 % | 100.0 % |
| tape 5.0 cm, stubs 2.5 cm (twin default) | 1 | 100.0 % | 100.0 % |
| tape 5.0 cm, stubs 2.5 cm (twin default) | 2 | 99.0 % | 99.0 % |
| tape 4.5 cm, stubs 2.5 cm | 0 | 100.0 % | 100.0 % |
| tape 4.5 cm, stubs 2.5 cm | 1 | 99.7 % | 99.7 % |
| tape 4.5 cm, stubs 2.5 cm | 2 | 99.3 % | 99.3 % |
| tape 4.5 cm, clean corners | 0 | 100.0 % | 100.0 % |
| tape 4.5 cm, clean corners | 1 | 99.7 % | 99.7 % |
| tape 4.5 cm, clean corners | 2 | 99.3 % | 99.3 % |
| **tape seen as 4.0 cm, clean corners (like the real floor)** | 0 | **60.7 %** | **100.0 %** |
| **tape seen as 4.0 cm, clean corners (like the real floor)** | 1 | **55.3 %** | **100.0 %** |
| **tape seen as 4.0 cm, clean corners (like the real floor)** | 2 | **59.3 %** | **99.3 %** |

Failures of the old rule on the real-like floor were wrong nodes, crashes into boxes and
false "no path" results, all caused by missed corners (the robot believes it is one node
behind where it really is).

Square test (F F R x4 from corner (0,0) facing E), node reached after each F:

| Floor | Rule | Nodes reached |
|---|---|---|
| tape 4.0, clean corners | old | (0,1) (1,2) (1,1) (1,0) (0,1) (1,2) (1,1) (1,0): wrong, the same top-half loop the REAL robot drove |
| tape 4.0, clean corners | new | (0,1) (0,2) (1,2) (2,2) (2,1) (2,0) (1,0) (0,0): correct |
| tapes 3.8-4.5, robot 1 cm off-centre either side | new | correct in every case |

Conclusions:
1. The twin reproduced the real failure exactly once its floor matched the real one:
   the error came from the floor model (sensor width, corner stubs), not from the logic.
2. The new rule fixes it (55-61 % -> 99-100 %) and gives IDENTICAL results on the
   twin's default floor, so all earlier simulation results stay valid.
   Correction (2026-12-22): this holds for the table above only. In the 1000-mission noise study
   (`success_vs_noise.md`) the edge rule changes the results: 99.4 -> 99.6 % correct at noise level 1,
   but 81.9 -> 76.3 % at level 6 (wrong-node outcomes 11 -> 60).
3. The real robot then passed the square and both box missions.
