# Calibration kit

Measures on the real robot the values the digital twin had to assume, fits them, and
checks the fitted twin on separate runs. One lab session of about two hours.
Step by step (Vietnamese): [LAB_SHEET_vi.md](LAB_SHEET_vi.md).

**Status:** tested on made-up data with a fake ESP32, and smoke-tested under a MicroPython
build for the browser. Nothing here has run on the robot yet.

**Known problem outside this kit:** `NodeFault.__init__` in `../node_layer.py` calls
`Exception.__init__`, which that MicroPython build does not have. A robot fault then raises
`AttributeError`. `cal.py` catches it in the square test; the firmware itself is not changed.

## Files

| file | where it runs | what it is |
|---|---|---|
| `board/cal.py`, `board/main.py` | ESP32 (MicroPython) | the test programs; back up the robot's own `main.py` first |
| `measurements_template.json` | you | the ruler and tape-measure values |
| `fit_calibration.py` | PC | fits the values, writes `calibration.json` and `calibration_report.md` |
| `calibrated.py` | PC | loads the fitted values into the twin |
| `fake_board.py`, `make_synthetic.py`, `test_calibration.py` | PC | a fake ESP32, a made-up session, the tests |

## Use

```
pip install -r simulation/calibration/requirements.txt
python simulation/calibration/fit_calibration.py simulation/calibration/data/<date>
```

```python
# from a script in simulation/, with simulation/calibration on sys.path
import calibrated, twin
cfg, noise = calibrated.load("calibration/data/<date>/calibration.json")
rec = twin.run_mission({(1, 1)}, cfg=cfg, noise=noise)
```

`agv_config.py` and the firmware are not changed.

## What is fitted, and from what

| twin value | measured with |
|---|---|
| `TAPE_W_CM`, `TAPE_OVERHANG_CM`, `IR_PITCH_CM` | IR sweep across a tape along a ruler |
| `SONAR_HALF_ANGLE_DEG` | box moved sideways at 20 and 40 cm |
| `sonar_sigma_cm`, `sonar_miss`, `sonar_false_pos` | 200 pings at a box and at nothing |
| `MOTOR_TAU_S`, speed at each PWM | stripe edge times, from rest |
| `TRACK_CM` (effective), `turn_error` | arm times while spinning on a crossing |
| `wheel_imbalance` | end position of timed drives |
| `ir_flip` | short blips in the driving runs |

Only `fit` records produce values. `check` records (30 cm box, other PWM values, short
pulses, the outer square) compare the default twin with the calibrated one.

## Limits

* `wheel_slip` cannot be measured without encoders and keeps its assumed value.
* The sonar's constant bias is reported but the twin has no setting for it.
* One motor lag is fitted; it includes start delay and is used for braking too.
* A constant left/right bias is folded into the twin's random `wheel_imbalance`.
* `turn_error` rests on few repeats and is rough.

## Try it on made-up data

```
python simulation/calibration/make_synthetic.py synthetic_session
python simulation/calibration/fit_calibration.py synthetic_session
python simulation/calibration/test_calibration.py
```

The report is headed **MADE-UP DATA**, and `calibrated.load` refuses such a file unless
`allow_synthetic=True`.
