# calibrated.py -- the twin's Config with the values measured in a lab session.
# agv_config.py is not changed. Use:
#
#   import calibrated, twin
#   cfg, noise = calibrated.load("simulation/calibration/data/2026-12-28/calibration.json")
#   rec = twin.run_mission({(1, 1)}, cfg=cfg, noise=noise)

import json
import os
import sys
from dataclasses import dataclass

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from agv_config import Config, Noise, REALISTIC

PLAIN = ("TAPE_W_CM", "TAPE_OVERHANG_CM", "IR_PITCH_CM", "SONAR_HALF_ANGLE_DEG",
         "MOTOR_TAU_S", "TRACK_CM")


@dataclass
class CalibratedConfig(Config):
    MOTOR_TABLE: tuple = ()       # ((pwm, cm/s), ...) as measured; empty = old line

    def wheel_speed(self, pwm):
        t = self.MOTOR_TABLE
        if not t:
            return Config.wheel_speed(self, pwm)
        p = abs(pwm)
        if p <= t[0][0]:
            return t[0][1]
        for (p0, v0), (p1, v1) in zip(t, t[1:]):
            if p <= p1:
                return v0 + (v1 - v0) * (p - p0) / (p1 - p0)
        return t[-1][1]           # not measured above this: hold, do not extrapolate


def build(params, noise_values=None):
    """(cfg, noise) from the fitted values; anything not measured keeps its default."""
    kw = {k: params[k] for k in PLAIN if k in params}
    if "MOTOR_TABLE" in params:
        kw["MOTOR_TABLE"] = tuple((float(p), float(v)) for p, v in params["MOTOR_TABLE"])
    values = dict(REALISTIC.__dict__)
    values.update(noise_values or {})
    return CalibratedConfig(**kw), Noise(**values)


def load(path, allow_synthetic=False):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    if data.get("synthetic") and not allow_synthetic:
        raise ValueError("%s was fitted to MADE-UP data; pass allow_synthetic=True only for tests" % path)
    return build(data["params"], data.get("noise"))
