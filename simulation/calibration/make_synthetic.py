# make_synthetic.py -- a MADE-UP calibration session, produced by running the
# real board programs on fake_board.py. Used to test fit_calibration.py.
#
#   python simulation/calibration/make_synthetic.py out_folder
#
# The numbers in TRUTH are invented. They say nothing about the real robot.

import json
import math
import os
import random
import sys

import fake_board

TRUTH = {
    "tape_cm": 4.5, "tape_seen_cm": 4.05, "ir_pitch_cm": 2.20,
    "sonar_half_deg": 19.0, "sonar_sigma_cm": 0.35, "sonar_miss": 0.03,
    "sonar_false_pos": 0.015, "sonar_bias_cm": 0.3,
    "tau_s": 0.085, "track_cm": 12.6, "imbalance": 0.025, "turn_error": 0.02, "ir_flip": 0.0005,
    "speed": ((70, 6.0), (90, 14.5), (105, 18.0), (120, 21.2), (135, 23.9), (150, 26.3),
              (170, 29.2), (190, 31.5)),
}
STRIPES = ((1.0, 5.5), (11.0, 15.5), (21.0, 25.5), (31.0, 35.5), (41.0, 45.5))
BOX = 8.0
MARK = "# SYNTHETIC: made-up data from make_synthetic.py, not measured on the robot"


def true_speed(truth, pwm):
    return fake_board.curve(truth["speed"], pwm)


def make_session(folder, seed=0):
    os.makedirs(folder, exist_ok=True)
    for f in ("cal_log.csv", "cal_next.txt"):
        if os.path.exists(os.path.join(folder, f)):
            os.remove(os.path.join(folder, f))
    with open(os.path.join(folder, "cal_log.csv"), "w") as f:
        f.write(MARK + "\n")
    rng = random.Random(seed)
    world = fake_board.World(TRUTH, seed)
    cal = world.load_cal(folder)
    hal = cal._hal()
    button = cal._button()
    ahead = fake_board.AHEAD

    # --- IR sweeps: the robot slides sideways across one tape
    for set_, step, zero in (("fit", 0.25, 3.1), ("check", 0.5, 7.35)):
        world.put()
        world.tape_line(0.0)
        for k in range(int(12.0 / step) + 1):
            offset = -6.0 + k * step          # robot centre right of the tape
            shown = zero + offset + rng.gauss(0.0, 0.03)
            world.answers.append((lambda o=offset: world.put(0.0, o, 0.0), "%.2f" % shown))
        cal.ir(set_)

    # --- sonar cone and noise: box ahead of a standing robot
    def place(dist, lat):
        def f():
            world.put()
            x0 = ahead + dist
            world.box = (x0, lat - BOX / 2, x0 + BOX, lat + BOX / 2)
        return f

    world.tape = []
    for set_, dist in (("fit", 20), ("fit", 40), ("check", 30)):
        for lat in range(-22, 23, 2):
            world.answers.append((place(dist, lat), str(lat)))
        cal.cone(set_, dist)
    for set_, dist in (("fit", 20), ("check", 30)):
        place(dist, 0.0)()
        cal.noise(set_, "box", dist)
        world.box = None
        cal.noise(set_, "empty")

    # --- driving
    for i, step in enumerate(cal.SEQUENCES["ladder"]):
        world.ladder_floor(STRIPES)
        world.put(rng.gauss(0.0, 0.05), 0.0, rng.gauss(0.0, 0.01))
        cal.run_one(hal, button, "ladder", i)
        world.advance(1000000)
    for i, step in enumerate(cal.SEQUENCES["spin"]):
        world.grid()
        # axle on the centre crossing, middle sensor on the east arm
        world.put(30.0, 30.0, rng.gauss(0.0, 0.05))
        cal.run_one(hal, button, "spin", i)
        world.advance(1000000)
    timed = {}
    for i, step in enumerate(cal.SEQUENCES["timed"]):
        world.tape = []
        world.put()
        cal.run_one(hal, button, "timed", i)
        world.advance(1000000)
        timed["T%d" % (i + 1)] = {"distance_cm": round(world.x + rng.gauss(0, 0.1), 1),
                                  "right_cm": round(world.y + rng.gauss(0, 0.1), 1)}
    for i in range(len(cal.SEQUENCES["square"])):
        world.grid()
        world.put(0.0, 0.0, 0.0)
        cal.run_one(hal, button, "square", i)
        world.advance(1000000)

    meas = {"synthetic": True, "tape_width_cm": [4.5, 4.5, 4.5], "box_width_cm": BOX,
            "ladder_edges_cm": [list(s) for s in STRIPES], "start_mark_accuracy_cm": 0.2,
            "timed": timed}
    with open(os.path.join(folder, "measurements.json"), "w") as f:
        json.dump(meas, f, indent=1)


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "synthetic_session"
    make_session(out, int(sys.argv[2]) if len(sys.argv) > 2 else 0)
    print("MADE-UP session written to", out)
