# Real vs twin, measured from video

All 19 videos of the real runs were usable and are included: M0 to M4 (three takes each), T4 (two takes), T5 and T6. No video was dropped and no run was trimmed to look better. The videos are not in the repository.

## Result

The twin's path differs from the real one by **1.31 cm RMS** sideways over the 14 runs where the robot drives (mean 1.04 cm, worst 3.17 cm). If the measured grid is stretched back to a perfect square, which removes the taping error the twin does not model, the figure is 1.05 cm RMS (worst 2.75 cm).

No twin parameter was changed for this comparison. Its speeds come from earlier tests on the robot.

![Paths](paths.png)

## Per run

All distances are in cm. *Cross-track* is the sideways distance from the twin's path. *Same time* is the distance between robot and twin at the same moment after motion starts, so it also counts being early or late. *End* is the distance between the two stopping points. *Heading* is the final heading of the robot minus the twin's, in degrees. *Fit* is the median match score of the tracker (higher is better).

| Run | Cross-track mean | RMS | Max | Same time mean | Max | End | Heading | Fit |
|---|---|---|---|---|---|---|---|---|
| M0 take 1 | 0.94 | 1.20 | 2.78 | 1.63 | 2.91 | 1.71 | +0 | 1.08 |
| M0 take 2 | 0.75 | 1.04 | 2.64 | 1.57 | 3.21 | 2.08 | +1 | 1.08 |
| M0 take 3 | 0.98 | 1.23 | 2.67 | 1.43 | 2.67 | 1.88 | +2 | 1.08 |
| M1 take 1 | 1.33 | 1.58 | 3.01 | 3.46 | 6.43 | 1.80 | -2 | 1.06 |
| M1 take 2 | 1.38 | 1.66 | 3.00 | 4.39 | 8.14 | 1.93 | +1 | 1.04 |
| M1 take 3 | 1.39 | 1.63 | 2.93 | 3.39 | 6.56 | 1.78 | -3 | 1.03 |
| M2 take 1 | 1.01 | 1.33 | 3.07 | 2.43 | 5.45 | 1.61 | +2 | 1.07 |
| M2 take 2 | 0.79 | 1.09 | 2.49 | 2.17 | 4.71 | 2.17 | +0 | 1.08 |
| M2 take 3 | 0.65 | 0.96 | 2.56 | 1.46 | 2.81 | 2.04 | +1 | 1.08 |
| M3 take 1 | 0.93 | 1.14 | 2.67 | 3.46 | 6.65 | 2.74 | +14 | 1.06 |
| M3 take 2 | 1.07 | 1.32 | 3.17 | 3.98 | 8.20 | 2.74 | +8 | 1.06 |
| M3 take 3 | 0.93 | 1.10 | 2.18 | 2.65 | 5.28 | 2.86 | +9 | 1.07 |
| M4 take 1 | - | - | - | 1.45 | 1.62 | 1.59 | -15 | 1.10 |
| M4 take 2 | - | - | - | 1.29 | 1.43 | 1.31 | -12 | 1.14 |
| M4 take 3 | - | - | - | 1.31 | 1.54 | 0.99 | -11 | 1.12 |
| T4 take 1 | - | - | - | - | - | 0.82 | +74 | 1.05 |
| T4 take 2 | - | - | - | - | - | 0.33 | +78 | 1.05 |
| T5 take 1 | 0.35 | 0.39 | 0.62 | 0.87 | 1.66 | 0.40 | +2 | 1.14 |
| T6 take 1 | 1.28 | 1.53 | 3.17 | - | - | 1.62 | +9 | 1.08 |

No cross-track figure is given for M4 and T4: the robot only turns, so there is no path. No same-time figure is given for T4 and T6: these test modes pause between commands and the twin does not.

![Cross-track error](cross_track.png)

![Distance at the same time](error_over_time.png)

## Turns

Angles in degrees, in the order of the commands.

| Run | Measured | Twin |
|---|---|---|
| M4 take 1 | 108 | 93 |
| M4 take 2 | 105 | 93 |
| M4 take 3 | 102 | 93 |
| T4 take 1 | 96, 109, 119, 185 | 93, 97, 187, 180 |
| T4 take 2 | 101, 116, 118, 183 | 93, 97, 187, 180 |
| T6 take 1 | 101, 98, 106, 98 | 89, 89, 90, 90 |

![T4 turns](t4_turns.png)

In T4 the first turn-around (third command) stopped at about 119 degrees in both takes. See [how it works](../../../docs/how-it-works.md#what-the-video-showed-that-the-logs-did-not) for the likely cause.

## How accurate the tracking is

| Check | Result |
|---|---|
| Grid fit in the image, 19 videos | 0.046 to 0.057 cm RMS |
| 60 points on the robot, marked by eye in 31 frames, against the tracked pose | RMS 0.42, median 0.34, 95th percentile 0.79, max 0.93 cm |
| Same, after removing the average offset of each kind of point | RMS 0.28 cm |
| Changing the robot model's dimensions (first rough sizes against fitted ones, 3 videos) | path moves 0.3 to 0.4 cm on average, heading about 2.4 degrees |

Read these with the following in mind:

- The hand-marked points are **not an independent check**: they were marked by the same party that wrote the tracker, on frames without any overlay. They are in `hand_points.json`.
- The sonar points sit 0.4 cm ahead of where the model puts them, so positions may be off by that much along the robot's length.
- There is one camera. Parts of the robot that it cannot see, or that a box hides, are filled in by the 3D model.
- A grid fit error is a fit error, not the position error of the robot, which stands above the floor.
- Heading is less accurate than position, especially in the middle of a fast turn.
- The robot model's dimensions were fitted to three of the videos (M0 take 1, T4 take 1, T6). This calibrates the tracker only; nothing from it enters the twin.

## Reproduce

```
pip install -r simulation/video/requirements.txt
python simulation/video/track.py VIDEO_DIR WORK_DIR    # videos are named <run>_real.mp4; about 7 minutes on 2 cores
python simulation/video/report.py WORK_DIR             # metrics.json and tracks/
python simulation/video/plots.py                       # figures, no videos needed
```

`tracks/<run>.json` holds the measured path (time from the start of motion, x, y, heading) and the twin's. x points east and y south, in cm, from the top-left crossing.
