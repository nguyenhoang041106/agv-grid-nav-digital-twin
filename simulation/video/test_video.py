"""Tests for the video measurement tools.  python simulation/video/test_video.py

They use synthetic cameras and images, so no video files are needed.
"""

import math
import os
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import geometry


def synthetic_camera(k1=0.0):
    """A camera like the real one: 110 cm from the grid centre, looking down at it."""
    return geometry.Camera.look_at(eye=(32.0, 125.0, 75.0), target=(30.0, 27.0, 0.0),
                                   f=1000.0, size=(1280, 720), k1=k1)


def draw_floor(cam, nodes=None):
    """The tape grid as the camera would see it: light floor, dark tape."""
    ss = 4
    big = np.full((720 * ss, 1280 * ss), 190, np.uint8)
    for outline, value in geometry.tape_polygons(nodes):
        px = cam.project(geometry.densify(outline, 1.0)) * ss
        cv2.fillPoly(big, [np.round(px).astype(np.int32)], value)
    return cv2.resize(big, (1280, 720), interpolation=cv2.INTER_AREA)


class GeometryTest(unittest.TestCase):
    def test_floor_point_survives_project_and_back(self):
        cam = synthetic_camera(k1=-0.05)
        pts = np.array([[0.0, 0.0, 0.0], [60.0, 60.0, 0.0], [13.0, 41.0, 0.0]])
        back = cam.to_floor(cam.project(pts))
        np.testing.assert_allclose(back, pts[:, :2], atol=0.01)

    def test_to_floor_at_height_removes_parallax(self):
        cam = synthetic_camera()
        top = np.array([[30.0, 30.0, 6.0]])
        np.testing.assert_allclose(cam.to_floor(cam.project(top), z=6.0), [[30.0, 30.0]], atol=0.01)
        self.assertGreater(np.linalg.norm(cam.to_floor(cam.project(top)) - [30.0, 30.0]), 2.0)

    def test_calibration_recovers_a_known_camera_from_its_picture(self):
        truth = synthetic_camera(k1=-0.03)
        img = draw_floor(truth)
        rough = truth.project(geometry.HOLE_CORNERS) + np.random.default_rng(1).normal(0, 3.0, (16, 2))
        cam, info = geometry.calibrate(img, geometry.HOLE_CORNERS, rough)
        check = np.array([[x, y, z] for x in (0, 30, 60) for y in (0, 30, 60) for z in (0, 8)], float)
        err = np.linalg.norm(cam.project(check) - truth.project(check), axis=1)
        self.assertLess(err.max(), 2.0)          # pixels, including 8 cm above the floor
        self.assertLess(info["rms_px"], 0.5)

    def test_calibration_measures_a_crooked_hand_laid_grid(self):
        truth = synthetic_camera()
        nodes = geometry.nominal_nodes()
        nodes[2, 2] += (0.9, 1.2)                # bottom right corner pulled out
        img = draw_floor(truth, nodes)
        rough = truth.project(geometry.hole_corners(nodes))
        cam, info = geometry.calibrate(img, geometry.HOLE_CORNERS, rough)
        np.testing.assert_allclose(info["nodes"][2, 2], nodes[2, 2], atol=0.5)
        np.testing.assert_allclose(info["nodes"][0, 0], (0.0, 0.0), atol=0.4)
        self.assertLess(info["rms_px"], 0.5)

    def test_hand_picked_points_follow_a_camera_that_was_bumped(self):
        rng = np.random.default_rng(3)
        noise = cv2.GaussianBlur(rng.integers(0, 255, (720, 1280)).astype(np.uint8), (0, 0), 2)
        shift = np.float32([[1, 0, 9], [0, 1, -12]])
        moved = cv2.warpAffine(noise, shift, (1280, 720), borderMode=cv2.BORDER_REFLECT)
        pts = np.array([[400.0, 100.0], [900.0, 500.0]])
        np.testing.assert_allclose(geometry.register(noise, moved, pts), pts + (9, -12), atol=1.0)


if __name__ == "__main__":
    unittest.main()
