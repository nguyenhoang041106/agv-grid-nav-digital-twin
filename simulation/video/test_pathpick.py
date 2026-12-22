import math
import unittest

from pathpick import choose_path, merge_candidates


def c(x, y, deg, score):
    return ((x, y, math.radians(deg)), score)


class ChoosePath(unittest.TestCase):
    def test_one_frame_distractor_does_not_pull_the_path(self):
        frames = [[c(0, 0, 0, .9)],
                  [c(0.2, 0, 0, .9), c(0.2, 0, 180, .95)],
                  [c(0.4, 0, 0, .9)]]
        self.assertEqual(choose_path(frames, dt=1 / 30.), [0, 0, 0])

    def test_leaves_a_wrong_lock_when_a_much_better_pose_appears(self):
        wrong, right = c(3, 1, 150, .75), c(0, 0, 0, .99)
        frames = [[wrong]] * 3 + [[wrong, right]] * 30
        self.assertEqual(choose_path(frames, dt=1 / 30.)[-30:], [1] * 30)

    def test_heading_wraps_around(self):
        frames = [[c(0, 0, 359, .9)], [c(0, 0, 1, .9), c(0, 0, 180, .91)]]
        self.assertEqual(choose_path(frames, dt=1 / 30.), [0, 0])


class Merge(unittest.TestCase):
    def test_keeps_best_of_near_duplicates_and_drops_poor_ones(self):
        got = merge_candidates([c(0, 0, 0, .9), c(0.3, 0, 3, .95), c(0, 0, 180, .9), c(5, 5, 0, .5)])
        self.assertEqual([round(s, 2) for _, s in got], [.95, .9])


if __name__ == "__main__":
    unittest.main()
