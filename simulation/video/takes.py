"""The filmed runs: what was on the floor and what the robot was told to do."""

import math

_NORTH_EAST_SOUTH_WEST = "NESW"
BOX_HEIGHT = 11.5
# two tissue boxes, 21.5 x 4 x 11.5 cm: (node, size along x, size along y)
_ACROSS, _ALONG = (21.5, 4.0), (4.0, 21.5)

# hand-picked pixels of geometry.HOLE_CORNERS in the reference take
REFERENCE = "M0_nobox_t1"
ROUGH_PIXELS = [(452, 101), (670, 102), (669, 251), (434, 250), (707, 104), (914, 108), (942, 256), (711, 253),
                (425, 281), (671, 283), (667, 488), (385, 482), (713, 284), (952, 287), (996, 503), (717, 491)]
# pictures the empty floor is built from: the robot stands in a different place in each
PLATE_TAKES = ("T4_turns_t1", "M0_nobox_t1")
PLATE_END_TAKE = "M0_nobox_t1"


class Take:
    def __init__(self, run_id, start=(0, 0), heading="S", boxes=(), script=None):
        self.id = run_id
        self.start = start
        self.heading = _NORTH_EAST_SOUTH_WEST.index(heading)
        self.boxes = [(node, size[0], size[1]) for node, size in boxes]
        self.script = script        # test modes: a fixed command list; None = a mission

    @property
    def heading_rad(self):          # 0 = east, clockwise, as recording.heading_angle
        return (self.heading - 1) * math.pi / 2.0

    @property
    def scenario(self):
        return self.id.rsplit("_t", 1)[0]


def _missions():
    layouts = {
        "M0_nobox": (),
        "M1_box_1_0": (((1, 0), _ACROSS),),
        "M2_box_1_1": (((1, 1), _ACROSS),),
        "M3_box_1_0_box_1_2": (((1, 0), _ACROSS), ((1, 2), _ACROSS)),
        "M4_box_1_0_box_0_1": (((1, 0), _ACROSS), ((0, 1), _ALONG)),
    }
    return [Take("%s_t%d" % (name, n), boxes=boxes) for name, boxes in layouts.items() for n in (1, 2, 3)]


TAKES = {t.id: t for t in _missions() + [
    Take("T4_turns_t1", start=(1, 1), script="LRUU"),
    Take("T4_turns_t2", start=(1, 1), script="LRUU"),
    Take("T5_hop_t1", script="F"),
    Take("T6_square_t1", heading="E", script="FFR" * 4),
]}
