"""Tracker tests on synthetic pictures.  python simulation/video/test_tracking.py"""

import math
import os
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import robot_model
import tracker
from test_video import synthetic_camera, draw_floor

SIZES = robot_model.SIZES


def picture(cam, pose=None):
    floor = cv2.cvtColor(draw_floor(cam), cv2.COLOR_GRAY2BGR)
    floor[floor[:, :, 0] > 100] = (130, 170, 200)          # wooden floor colour
    if pose is not None:
        robot_model.paint(floor, cam, pose, SIZES)
    return floor


class TrackingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cam = synthetic_camera()
        cls.background = picture(cls.cam)

    def fit(self, truth, guess):
        obs = tracker.observe(picture(self.cam, truth), self.background)
        return tracker.fit_pose(self.cam, obs, guess, SIZES)[0]

    def test_recovers_a_pose_on_bare_floor(self):
        truth = (14.0, 41.0, math.radians(75))
        x, y, th = self.fit(truth, (12.5, 42.2, math.radians(60)))
        self.assertLess(math.hypot(x - truth[0], y - truth[1]), 0.3)
        self.assertLess(abs(math.degrees(th - truth[2])), 3.0)

    def test_recovers_a_pose_over_black_tape(self):
        truth = (30.0, 30.0, math.radians(90))             # on the centre crossing
        x, y, th = self.fit(truth, (31.0, 28.8, math.radians(101)))
        self.assertLess(math.hypot(x - truth[0], y - truth[1]), 0.5)
        self.assertLess(abs(math.degrees(th - truth[2])), 4.0)

    def test_front_and_back_are_not_confused(self):
        truth = (15.0, 30.0, math.radians(0))
        x, y, th = tracker.search_pose(
            self.cam, tracker.observe(picture(self.cam, truth), self.background),
            (15.0, 30.0, math.radians(180)), SIZES)[0]
        self.assertLess(abs(math.degrees(math.remainder(th - truth[2], 2 * math.pi))), 5.0)

    def test_hidden_part_behind_a_box_does_not_drag_the_pose(self):
        truth = (30.0, 8.0, math.radians(90))
        box = tracker.cuboid((30.0, 30.0), 21.5, 4.0, 11.5)     # between camera and robot
        img = picture(self.cam, truth)
        back = picture(self.cam)
        for im in (img, back):
            cv2.fillConvexPoly(im, cv2.convexHull(self.cam.project(box).astype(np.int32)), (20, 150, 200))
        obs = tracker.observe(img, back)
        x, y, th = tracker.fit_pose(self.cam, obs, (30.8, 9.0, math.radians(84)), SIZES, [box])[0]
        self.assertLess(math.hypot(x - truth[0], y - truth[1]), 0.7)


if __name__ == "__main__":
    unittest.main()
