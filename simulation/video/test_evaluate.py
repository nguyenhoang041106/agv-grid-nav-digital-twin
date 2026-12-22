import math
import unittest

import numpy as np

import evaluate as ev


def track(parts, fps=30.0):
    """parts: [(seconds, x1, y1, deg1)] driven linearly from the last pose."""
    rows, pose, t = [], np.array([0.0, 0.0, 0.0]), 0.0
    for secs, x, y, deg in parts:
        end = np.array([x, y, math.radians(deg)])
        n = int(round(secs * fps))
        for k in range(1, n + 1):
            p = pose + (end - pose) * k / n
            rows.append([t, p[0], p[1], p[2]])
            t += 1.0 / fps
        pose = end
    return np.array(rows)


class Metrics(unittest.TestCase):
    def test_distance_to_a_polyline_uses_segments_not_vertices(self):
        d = ev.point_to_path(np.array([[5.0, 2.0], [-3.0, 4.0]]), np.array([[0.0, 0.0], [10.0, 0.0]]))
        np.testing.assert_allclose(d, [2.0, 5.0])

    def test_resample_ignores_time_spent_standing_still(self):
        p = np.array([[0, 0]] * 100 + [[10, 0]], float)
        q = ev.resample(p, 1.0)
        self.assertEqual(len(q), 11)
        np.testing.assert_allclose(q[:, 0], np.arange(11.0))

    def test_motion_start_skips_a_hand_nudge(self):
        tr = track([(1, 0, 0, 0), (0.2, 1.5, 0, 8), (2, 1.5, 0, 8), (1, 21.5, 0, 8), (1, 21.5, 0, 8)])
        start, end = ev.motion_window(tr)
        self.assertAlmostEqual(tr[start, 0], 3.2, delta=0.12)
        self.assertAlmostEqual(tr[end, 0], 4.2, delta=0.12)

    def test_constant_side_offset_is_the_cross_track_error(self):
        real = track([(1, 0, 3, 0), (3, 60, 3, 0), (1, 60, 3, 0)])
        real[:30, 2] = 3.0
        twin = track([(0.5, 0, 0, 0), (3, 60, 0, 0), (1, 60, 0, 0)])
        m = ev.path_metrics(real, twin)
        self.assertAlmostEqual(m["xt_mean"], 3.0, places=2)
        self.assertAlmostEqual(m["xt_max"], 3.0, places=2)
        self.assertAlmostEqual(m["time_mean"], 3.0, delta=0.05)     # aligned at motion start
        self.assertAlmostEqual(m["end_cm"], 3.0, places=2)

    def test_turn_angles_are_signed_and_split_by_pauses(self):
        tr = track([(1, 0, 0, 0), (1, 0, 0, -95), (1, 0, 0, -95), (1, 0, 0, 16), (1, 0, 0, 16)])
        np.testing.assert_allclose(ev.turns(tr), [-95, 111], atol=1.0)


class GridCorrection(unittest.TestCase):
    def test_measured_nodes_map_to_their_ideal_places(self):
        nodes = np.array([[[c * 30.0 + 0.4 * r, r * 30.0 - 0.3 * c] for c in range(3)] for r in range(3)])
        got = ev.to_ideal(nodes.reshape(-1, 2), nodes, 30.0)
        want = np.array([[c * 30.0, r * 30.0] for r in range(3) for c in range(3)])
        np.testing.assert_allclose(got, want, atol=1e-6)

    def test_a_point_half_way_along_a_skewed_line_maps_half_way(self):
        nodes = np.array([[[0, 0], [30, 1]], [[1, 30], [32, 33]]], float)
        mid = (nodes[1, 0] + nodes[1, 1]) / 2
        np.testing.assert_allclose(ev.to_ideal(mid[None], nodes, 30.0), [[15, 30]], atol=1e-6)


if __name__ == "__main__":
    unittest.main()
