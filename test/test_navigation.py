import math
import unittest

import numpy as np
from scipy.ndimage import distance_transform_edt

from uoa_core.navigation import CourseMap, follow, sonar_hits


class NavigationTests(unittest.TestCase):
    def test_nps_column_reversal_with_inverted_mount(self):
        # The 5 m panel experiment placed a reflector to port of the ROV.
        image = np.zeros((101, 512), np.uint8)
        image[50, 384] = image[70, 384] = 120
        image[1, 256] = 255
        a = np.linspace(-math.pi / 4, math.pi / 4, 512)
        points = sonar_hits(image, np.arange(101) * 0.1, a, (1.3, 0.0, 0.0), np.diag([1, -1, -1]))
        np.testing.assert_allclose(points, [[1.3 + 5 * math.cos(a[384]), 5 * math.sin(a[384])]])
        with self.assertRaises(ValueError):
            sonar_hits(image, np.arange(101) * 0.1, a[::-1], (0, 0, 0), np.eye(3))

    def test_incremental_field_matches_batch(self):
        m = CourseMap()
        for hits in ([[0, 0], [2, 5], [2, 5]], [[3, -4], [-100, 98], [12, 103], [99, -99]]):
            m.observe(hits)
        empty = ~m.hits
        empty[[0, -1], :] = False
        empty[:, [0, -1]] = False
        expected = np.minimum(4.5, distance_transform_edt(empty) * m.step)
        np.testing.assert_allclose(m.distance, expected)

    def test_detour_and_stale_route_braking(self):
        m = CourseMap()
        xy = np.array([0.0, 0.0])
        goal = [10, 0]
        direct = m.route(xy, goal)
        self.assertEqual(len(direct), 2)
        m.observe([[3, y] for y in np.arange(-2, 2.1, 0.25)])
        v, w, mode = follow(m, direct, xy, 0.0, 0.9, 0.0, 0.95)
        self.assertEqual((v, mode), (0.0, "BRAKE"))
        path = m.route(xy, goal)
        self.assertGreater(len(path), 2)
        self.assertGreaterEqual(m.clearance(path).min(), 2.0)
        self.assertEqual(path[-1], goal)

    def test_closed_goal_and_map_boundary(self):
        m = CourseMap()
        for x in (-4.0, 4.0):
            for y in np.arange(-4, 4.1, 0.25):
                m.observe([[x, y], [y, x]])
        self.assertEqual(m.route([0, 0], [8, 0]), [])
        self.assertEqual(m.route([0, 0], [101, 0]), [])

    def test_forward_sonar_alignment_and_turn(self):
        m = CourseMap()
        xy = np.zeros(2)
        path = m.route(xy, [5.0, 0.0])
        for yaw, ping in ((1.0, 1.0), (0.0, -0.35)):
            v, w, mode = follow(m, path, xy, yaw, 0.0, ping, 0.95)
            self.assertEqual((v, mode), (0.0, "TURN"))
        self.assertEqual(follow(m, path, xy, 0.0, 0.0, 0.0, 0.95), (0.95, 0.0, "TRACK"))
