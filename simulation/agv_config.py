# agv_config.py -- the ONE place for every dimension and tuning value of the
# AGV digital twin. All lengths are in cm, angles in degrees, times in ms unless
# the name says otherwise. Change a number here and twin, node layer, renderer
# and UI all follow.
#
# Desktop only (uses dataclasses). node_layer.py only READS attributes from a
# config object, so on the ESP32 any plain class with the same names works.

import math
import os
import sys
from dataclasses import dataclass, replace

# grid_nav.py lives one folder up in the project (simulation/ holds the new code).
_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.dirname(_HERE)):
    if _p not in sys.path:
        sys.path.append(_p)


@dataclass
class Noise:
    """Failure injection. All zero = perfect world."""
    ir_flip: float = 0.0          # probability one IR sample reads inverted
    sonar_sigma_cm: float = 0.0   # Gaussian range noise of one ping
    sonar_false_pos: float = 0.0  # probability a ping reports a phantom echo
    sonar_miss: float = 0.0       # probability a ping returns "no echo"
    wheel_slip: float = 0.0       # per-tick wheel speed noise (fraction, sigma)
    wheel_imbalance: float = 0.0  # per-mission L/R gain mismatch (fraction, sigma)
    turn_error: float = 0.0       # per-turn spin-rate error (fraction, sigma)

    def scaled(self, k):
        return Noise(*(getattr(self, f) * k for f in NOISE_FIELDS))


NOISE_FIELDS = ("ir_flip", "sonar_sigma_cm", "sonar_false_pos", "sonar_miss",
                "wheel_slip", "wheel_imbalance", "turn_error")

# "Level 1" = my estimate of a normal lab floor. Level k multiplies all of it.
REALISTIC = Noise(ir_flip=0.005, sonar_sigma_cm=0.5, sonar_false_pos=0.02,
                  sonar_miss=0.02, wheel_slip=0.03, wheel_imbalance=0.03,
                  turn_error=0.05)


def noise_level(k):
    return REALISTIC.scaled(k)


@dataclass
class Config:
    # ------------------------------------------------------------ arena
    NODE_SPACING_CM: float = 30.0
    TAPE_W_CM: float = 5.0
    TAPE_OVERHANG_CM: float = 2.5     # tape continues this far past the outer nodes
    OBSTACLE_CM: float = 8.0          # square box sitting on a node

    # ------------------------------------------------------------ robot body
    # Origin of the robot = AXLE = midpoint between the two front drive wheels.
    BODY_LEN_CM: float = 16.0
    BODY_W_CM: float = 13.0
    REAR_CM: float = 9.4              # rear edge behind the axle (caster side)
    SENSOR_AHEAD_CM: float = 6.35     # IR bar ahead of the axle
    SONAR_AHEAD_CM: float = 6.35      # HC-SR04 ahead of the axle
    IR_COUNT: int = 5
    IR_PITCH_CM: float = 2.22         # 8.89 cm outer to outer
    TRACK_CM: float = 11.43           # distance between the drive wheels
    WHEEL_D_CM: float = 3.2
    WHEEL_W_CM: float = 1.4           # drawing only

    # ------------------------------------------------------------ v3.3 firmware
    SENSOR_WEIGHTS: tuple = (-2, -1, 0, 1, 2)
    MAX_PWM: int = 200
    MIN_RUN_PWM: int = 70
    L_SCALE: float = 1.00
    R_SCALE: float = 1.05
    BASE_PWM: int = 150
    JUNCTION_FACTOR: float = 0.8
    RECOVERY_PWM: int = 135
    ALLOW_REVERSE: bool = False
    LOOP_MS: int = 10
    KP: float = 30.0
    KI: float = 0.0
    KD: float = 0.7
    D_SMOOTH: float = 0.6
    I_LIMIT: float = 40.0
    RECOV_TIME_MS: int = 3000
    LOST_STRAIGHT_MS: int = 1000
    US_TIMEOUT_US: int = 8000
    SONAR_PERIOD_MS: int = 40
    TURN_PWM: int = 120
    FWD_PWM: int = 110
    TURN_RATE_DEG_S: float = 225.0    # measured at TURN_PWM
    FWD_SPEED_CM_S: float = 18.0      # measured at FWD_PWM
    STEP_PAUSE_MS: int = 200

    # ------------------------------------------------------------ node layer
    JUNCTION_MIN_SENSORS: int = 4     # see README note: 3 is the NORMAL reading on 5 cm tape
    JUNCTION_EDGE_MIN: int = 3        # ...or this many WITH an outer sensor on (corner / edge T; 0 = off)
    JUNCTION_DEBOUNCE: int = 3        # consecutive loops that must agree
    HOP_BLIND_MS: int = 350           # ignore junctions right after leaving a node
    HOP_TIMEOUT_MS: int = 4000        # no junction after this long -> fault
    NODE_CREEP_CM: float = 7.0        # timed creep after the junction is seen (TWIN value, tuned in simulation, see README)
    # Real robot (Nov 18, 4.5 cm tape, battery). Coasting stop: creep 7.0 stopped 4 cm past the
    # node, 3.0 stopped on it. With the short brake (robot_main BRAKE_ON_STOP): 3.0 stops about
    # 2.5 cm short, so 5.5. The twin does not model the remaining difference, so
    # robot_main.Config.NODE_CREEP_CM must equal THIS value instead of NODE_CREEP_CM.
    NODE_CREEP_REAL_CM: float = 5.5
    SONAR_BLOCK_CM: float = 27.0      # median reading <= this -> next node blocked
    SONAR_SAMPLES: int = 3            # pings per check (median, like v3.3)
    TURN_SEARCH_WINDOW_DEG: float = 30.0   # last part of a turn is done slowly, looking for the line
    TURN_SEARCH_PWM: int = 90
    TURN_SEARCH_TIMEOUT_MS: int = 1500
    TURN_SEARCH_DEBOUNCE: int = 2      # loops the line must stay centred (1 = a single IR glitch can end a turn early)
    UTURN_LEFT: bool = True

    # ------------------------------------------------------------ sensors (model)
    SONAR_HALF_ANGLE_DEG: float = 15.0
    SONAR_RAYS: int = 11
    SONAR_MIN_CM: float = 2.0
    SONAR_MAX_CM: float = 200.0
    SONAR_PHANTOM_CM: tuple = (5.0, 25.0)   # range of a false-positive echo

    # ------------------------------------------------------------ physics (model)
    MOTOR_TAU_S: float = 0.05         # first-order lag of wheel speed
    PHYS_SUBSTEPS: int = 2            # physics steps per 10 ms control loop
    NODE_TOL_CM: float = 6.0          # "is the axle really on the node" tolerance

    # ---- derived motor model: wheel speed = K * (pwm - DEAD), fitted through
    # the two calibration points of v3.3 (forward test and turn test).
    @property
    def turn_wheel_speed(self):       # wheel speed during the 225 deg/s spin
        return math.radians(self.TURN_RATE_DEG_S) * self.TRACK_CM / 2.0

    @property
    def MOTOR_K(self):                # cm/s per PWM count
        return (self.turn_wheel_speed - self.FWD_SPEED_CM_S) / (self.TURN_PWM - self.FWD_PWM)

    @property
    def MOTOR_DEAD(self):             # PWM where the wheel just starts to move
        return self.FWD_PWM - self.FWD_SPEED_CM_S / self.MOTOR_K

    def wheel_speed(self, pwm):
        return self.MOTOR_K * max(0.0, abs(pwm) - self.MOTOR_DEAD)

    @property
    def FRONT_CM(self):               # front edge ahead of the axle
        return self.BODY_LEN_CM - self.REAR_CM

    def with_(self, **kw):
        return replace(self, **kw)


DEFAULT = Config()

if __name__ == "__main__":
    c = DEFAULT
    print("motor model: v = %.3f * (pwm - %.1f) cm/s" % (c.MOTOR_K, c.MOTOR_DEAD))
    for p in (c.TURN_SEARCH_PWM, c.FWD_PWM, c.TURN_PWM, c.BASE_PWM):
        print("  pwm %3d -> %.1f cm/s" % (p, c.wheel_speed(p)))
