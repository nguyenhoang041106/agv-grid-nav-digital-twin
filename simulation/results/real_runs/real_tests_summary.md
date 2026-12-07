# Real robot tests: summary (Nov 18)

Real grid: 3x3 nodes, 30 cm spacing, black tape 4.5 cm wide, clean 90-degree corners
(no tape past the outer nodes). All driving tests on battery (USB alone cannot power the
motors). Robot: ESP32 + MicroPython, TB6612FNG, 5 IR sensors 2.22 cm apart, HC-SR04,
IR bar and sonar 6.35 cm ahead of the axle.

The robot code was tested in stages, one function at a time (TEST_MODE in robot_main.py):
sensors -> sonar -> hop -> spin -> turns -> square -> mission.

## 1. IR sensors (static)

| Position of the bar | Pattern (left -> right) | Sensors on |
|---|---|---|
| Straight line, centred | 00100 or 00110 | 1-2 |
| Corner (best spot) | 4 on | 4 |
| T junction | 4 on | 4 |
| Crossing | 11111 | 5 |

Error sign: positive when the line is to the right of the bar (sensor order confirmed).
On 4.5 cm tape a straight line lights only 1-2 sensors (the twin with 5.0 cm tape: 3).

## 2. Sonar (HC-SR04, median of 3 pings, blocked if <= 27 cm)

| Situation | Reading | Decision |
|---|---|---|
| Nothing ahead | far / no echo | clear |
| 8 cm box on the next node | about 18 cm (mission: 18.6 cm; twin 19.6 cm) | BLOCKED |
| Box two nodes away | about 47 cm | clear |

No unstable readings. Threshold 27 cm kept.

## 3. Turn speed: 'spin' self-measurement

The robot spins on the centre crossing and times the 4 tape arms with its middle IR
sensor (one arm every 90 deg), so it measures its own turning speed without encoders.
After each spin it stops exactly when an arm reaches the middle sensor; the pattern
1.5 s later shows how far it slid after stopping.

| Run | Stop method | Battery | Spin at PWM 120 (L / R) | Spin at PWM 90 (L / R) | Pattern after stop | Slide after stop |
|---|---|---|---|---|---|---|
| 1 | coast (motors off) | mostly fresh | 209 / 209 deg/s | 151 / 152 deg/s | 00110 / 00100 (past centre) | about 20-25 deg |
| 2 | short brake | part-drained (about 1 h of tests) | 206 / 206 deg/s | 149 / 150 deg/s | 01100 / 00110 | none |
| 3 | short brake | freshly charged | 209 / 208 deg/s | 151 / 152 deg/s | 01100 / 00110 | none |

Findings:
- Coasting after the motors switch off carried the robot about 20-25 deg further: this
  was the cause of the inaccurate turns. Fix: stop() now uses the TB6612FNG short brake
  (IN1 = IN2 = HIGH; the motor's own back-EMF stops it, no current from the battery).
- Spin speed is the same left and right; the axle stayed within 0.5 cm of the crossing
  over 6 full turns (even gaps between arms).
- The midterm value 225 deg/s (measured by eye, including the coast) is about 7 % high.
- The motor model of the twin (linear fit through 2 points) predicts about 92 deg/s at
  PWM 90; the real robot does about 150 deg/s.
- Battery effect: part-drained vs charged = about 1.5 % slower. Small, but all timed
  values (creep, blind part of a turn) were calibrated on a charged battery.

## 4. Turns (L, R, U, U on the centre crossing)

| Version | Result |
|---|---|
| Coasting stop | L about 100-110 deg, R about 90 deg, U about 160-170 deg, different every run |
| Short brake | every turn ends with the IR bar on the correct line (after L 00110, R 01100, U 00110, U 00110); about 10 deg past the line by eye; times L 0.80 s, R 0.90 s, U 1.40 / 1.17 s |

The remaining 10 deg is corrected by the line follower in the next hop (the twin also
ends turns about 6 deg past the line).

## 5. Hop (one F: follow the line to the next node and stop with the axle on it)

The node is detected by the IR bar, which is 6.35 cm AHEAD of the axle, so the robot
then drives on for a timed "creep" to bring the axle onto the node.

| Stop method | Creep setting | Result |
|---|---|---|
| coast | 7.0 cm (twin value) | axle about 4 cm past the node (3 of 3 runs) |
| coast | 3.0 cm | on the node (3 of 4 runs), 1 run +0.5 cm |
| short brake | 3.0 cm | about 2.5 cm short (battery part-drained) |
| short brake | 5.5 cm | exactly on the node (3 of 3 runs, charged battery) = FINAL |

Changing the creep by 4 cm moved the stop by about 4 cm, so the speed value
(18 cm/s at PWM 110) is right; the rest was a fixed offset caused mostly by coasting.
With the brake the real value (5.5 cm) is 1.5 cm from the twin's 7.0 cm.

## 6. Square (outer ring, F F R x4 from a corner)

| Version | Result |
|---|---|
| Junction rule ">= 4 sensors" | FAILED: the robot drove the top-half loop (0,0)-(0,1)-(0,2)-(1,2)-(1,1)-(1,0) and missed every corner (those hops took about 2.8 s instead of 1.5 s). With extra tape stubs at the corners the corner was seen but the edge T (0,1) was missed instead. |
| New rule (see below) | PASSED: 8 hops of 1.40-1.57 s, 4 right turns of 0.80-0.84 s, back on the start corner |

Cause: at a one-sided junction (a clean corner, or a T on the edge met while driving
along the edge) tape sticks out on only one side of the line, so the bar sees only 3
sensors on tape (e.g. 00111). The IR sensors effectively see the 4.5 cm tape as about
4 cm. The twin's sensors are ideal points and its floor had small tape stubs past the
outer nodes, so in the twin a corner always lit 4 sensors.

The same failure was reproduced in the twin (clean corners, tape seen as 4.0 cm): it
drove exactly the same wrong loop. See ../junction_rule_real_floor.md.

New rule: a node is also detected when 3 sensors are on tape and one of them is an OUTER
sensor. A straight line cannot do this, because the tape is narrower than the 4.44 cm
between the middle and an outer sensor.

## 7. Mission: start (0,0) facing S, goal (2,2), one unknown 8 cm box

| Run | Box | Real commands | Real time | Twin commands | Twin time | Result |
|---|---|---|---|---|---|---|
| A | (1,0), directly ahead | L F F R F F | 8.30 s | L F F R F F | 8.44 s | ARRIVED, no divergence (11 actions identical) |
| B | (1,1), centre | F F L F F | 7.17 s | F F L F F | 7.49 s | ARRIVED, no divergence (9 actions identical) |

Real / twin time per action: F 0.94-0.97 (the real robot follows slightly faster: on
4.5 cm tape it never slows down on straights), L 0.99, R 1.07, sonar 1.03-1.17.
Logs: runA_box_1_0.txt, runB_box_1_1.txt; full comparison: runA_compare.md, runB_compare.md.
Further repeat runs of five scenarios (3 takes each) are logged in this folder as `M0` to `M4`.

## Changes made because of the real tests

| Change | Where | Why |
|---|---|---|
| Short brake in stop() (BRAKE_ON_STOP = True) | robot_main.py (real robot only) | coasting caused about 20-25 deg turn overshoot and part of the hop overshoot |
| NODE_CREEP_CM 7.0 -> 5.5 for the real robot | robot_main.py; agv_config.NODE_CREEP_REAL_CM | axle must stop on the node; the twin keeps 7.0 |
| Junction rule: also 3 sensors with an outer one (JUNCTION_EDGE_MIN = 3) | node_layer.py, agv_config.py, robot_main.py | clean corners and edge T's were missed on 4.5 cm tape |
| New test modes 'spin' (self-measured turn speed) and test_log.txt on the board | robot_main.py | measure on battery without a cable, no guessing by eye |

The twin's results with its original floor are identical before and after the junction
rule change, so all earlier simulation results stay valid.
