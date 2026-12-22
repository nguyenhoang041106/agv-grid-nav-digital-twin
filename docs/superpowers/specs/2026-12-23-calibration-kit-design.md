# Calibration kit: design

Date: 2026-12-23

## Intent

The twin assumes values that were never measured (sonar cone, motor lag, noise
levels) and a 5 cm tape although the real tape is 4.5 cm. One lab session of
about two hours should replace as many of these as the hardware allows, and say
which ones it cannot.

## Goals

- MicroPython test programs for the ESP32: no encoders, no Wi-Fi.
- A Vietnamese lab sheet with safety checks; first tests with wheels off the ground.
- A PC script that fits the twin's parameters from the files brought back.
- Fit runs and check runs are separate. No check run influences a fitted value.
- The script is tested on made-up data that is labelled as made-up everywhere.

## Non-goals

- No change to `twin.py`, `agv_config.py`, `node_layer.py` or `robot_main.py`.
- No automatic adoption: the fitted values are a JSON file that is loaded on request.

## How

| Quantity | Test on the robot | Fit |
|---|---|---|
| Tape width as the sensors see it, sensor pitch | slide the robot across a tape along a ruler | on/off positions of the 5 sensors |
| Sonar half angle | move a box sideways at set distances | the twin's own ray casting against hit / no hit |
| Sonar noise | 200 pings at a box, 200 at nothing | spread, misses, false echoes |
| Wheel speed against PWM, motor lag | drive from a rear stop over tape stripes | stripe edge times; one lag, one speed per PWM |
| Effective track width, turn spread | spin on a crossing | times of the arms |
| Wheel imbalance | timed straight drives, tape measure | sideways drift |

Choices made and why:

- Effective track width instead of the ruler value: the twin has one wheel speed
  curve, and tyre skid makes spinning slower than straight speed predicts.
- Speed curve as a table of measured points: the twin's line through two points is
  already known to be wrong at PWM 90.
- `CalibratedConfig` subclasses `Config`, so existing files stay untouched.
- Each motor run starts only on a BOOT button press.

## Not identifiable with this hardware

- `wheel_slip` (per-tick speed noise) averages out; it stays assumed.
- A constant left/right bias cannot be represented by the twin without changing it;
  it is reported and folded into the random imbalance.
- A brake lag different from the drive lag: the twin has one time constant.
