import math
import unittest

import numpy as np

import accuracy
import geometry


class HandPoints(unittest.TestCase):
    def test_residual_is_reported_in_the_robot_frame_in_cm(self):
        cam = geometry.Camera.look_at(eye=(30, 110, 80), target=(30, 30, 0), f=1070, size=(1280, 720))
        pose = (20.0, 30.0, math.pi / 2)                       # facing south
        a, b, z = accuracy.FEATURES["S"]
        # the click is where the feature would be if the robot stood 1 cm further forward
        click = cam.project(np.array([[pose[0] - b, pose[1] + a + 1.0, z]]))[0]
        da, db = accuracy.residual(cam, pose, "S", click)
        self.assertAlmostEqual(da, 1.0, places=2)
        self.assertAlmostEqual(db, 0.0, places=2)

    def test_hub_on_the_side_facing_the_camera_is_used(self):
        cam = geometry.Camera.look_at(eye=(30, 110, 80), target=(30, 30, 0), f=1070, size=(1280, 720))
        pose = (20.0, 30.0, 0.0)                               # facing east: right wheel is south
        click = cam.project(np.array([[20.0, 30.0 + accuracy.FEATURES["H"][1], accuracy.FEATURES["H"][2]]]))[0]
        np.testing.assert_allclose(accuracy.residual(cam, pose, "H", click), (0, 0), atol=0.02)


if __name__ == "__main__":
    unittest.main()
