import unittest
import math
import numpy as np
from scipy.spatial import cKDTree

from uoa_core.branch_planner import BranchPlanner, branches, channel, trajectories
from uoa_core.research_map import Survey


class ResearchTests(unittest.TestCase):
    def setUp(self):
        self.s = Survey(-76.0)
        self.xy = np.zeros(2)
        self.s.move(self.xy)
        self.m = self.s.core
        self.goal = np.array([12.0, 0.0])
        self.planner = BranchPlanner()

    def observe(self, t):
        a = np.linspace(-math.pi / 4, math.pi / 4, 512)
        image = np.zeros((401, 512), np.uint8)
        image[200, 245:265] = 130
        return self.s.observe(
            t,
            self.xy,
            image,
            np.arange(401) * 0.025,
            a,
            [1.3, 0.0, -75.4],
            np.diag([1.0, -1.0, -1.0]),
        )

    def test_sonar_shadow_and_duplicate(self):
        self.assertTrue(self.observe(1.0))
        self.assertFalse(self.observe(1.04))
        self.assertEqual(self.s.accepted, 1)
        self.assertGreater(self.m.f[80, 96], 0.5)
        self.assertGreater(self.m.s[80, 105], 0.8)
        self.assertEqual(self.m.o[80, 111], 0)
        self.assertEqual(self.m.p.max(), 0)

    def test_rolling_grid_preserves_world_and_exposes_unknown(self):
        self.observe(1.0)
        for xy in [[3.0, -4.0], [-1.0, 2.0]]:
            self.s.move(xy)
            col, row = self.s.cells([6.25, 0.0])
            self.assertEqual(self.m.last_hit[row, col], 1.0)
            self.assertTrue(self.m.history[0][2][row, col])
            self.assertFalse(self.m.o[:, 0].any())

    def test_two_passages_and_joint_choice(self):
        self.m.f.fill(1.0)
        self.m.o.fill(1.0)
        self.m.p[70:91, 105] = 0.8
        self.m.stamp = 1.0
        paths = branches(self.s, self.m.evaluate(1.0, self.xy), self.xy, self.goal)
        self.assertGreaterEqual(len(paths), 2)
        self.assertTrue(any(p["entrance"] is not None for p in paths))
        directions = [np.sign(p["path"][10, 1]) for p in paths]
        self.assertEqual(set(directions), {-1, 1})
        # Make the best structural passage unsupported just outside the body.
        sign = directions[0]
        self.m.f[90:, :] = 0 if sign > 0 else 1
        if sign < 0:
            self.m.f[:71, :] = 0
        v, w, mode = self.planner.decide(self.s, 1.0, self.xy, self.goal, -sign, 0.0, 0.0, 0.9)
        self.assertEqual(mode, "TRACK")
        self.assertGreater(v, 0)
        self.assertGreater(self.planner.report["selected"], 0)
        self.assertEqual(self.planner.report["branches"][0]["cut"], "UNKNOWN")

    def test_aging_restricts_stop(self):
        self.m.stamp = 1.0
        self.m.o.fill(1.0)
        self.m.f.fill(1.0)
        self.m.f[80, 86] = 0.501
        self.assertEqual(
            self.planner.decide(self.s, 1.0, self.xy, self.goal, 0.0, 0.0, 0.0, 0.9)[2], "FOOTPRINT"
        )

    def test_scan_and_resume(self):
        self.m.stamp = 1.0
        self.assertEqual(
            self.planner.decide(self.s, 1.0, self.xy, self.goal, 0.0, 0.0, 0.0, 0.9)[2], "SCAN"
        )
        self.assertGreater(self.planner.report["scan"]["expected"], 0)
        self.m.o.fill(1.0)
        self.m.f.fill(1.0)
        self.m.stamp = 2.0
        self.assertEqual(
            self.planner.decide(self.s, 2.0, self.xy, self.goal, 0.0, 0.0, 0.0, 0.9)[2], "TRACK"
        )
        self.assertIsNone(self.planner.scan)

    def test_rolling_turn_and_multiple_stops(self):
        controls, points, _ = trajectories(self.xy, 0.0, 0.8, 0.0, 0.8, 0.25)
        straight = points[(controls[:, 1] == 0) & (controls[:, 0] == 0.8)][0]
        self.assertEqual(straight.shape[0], 5)
        self.assertTrue(np.all(np.diff(straight[:, -1, 0]) < 0))
        np.testing.assert_allclose(
            straight[:, -1, 0], 0.8 * (np.arange(5)[::-1] * 0.3 + 0.3) + 0.8**2 / 1.7, atol=0.002
        )
        np.testing.assert_allclose(straight[:, :, 1], 0)
        self.assertGreater(points[controls[:, 1] > 0.3, 0, -1, 1].max(), 0.3)

    def test_disk_chain_truncated_at_unknown(self):
        path = np.array([[0.0, 0.0], [10.0, 0.0]])
        centers, radii, length, limit = channel(self.s, path, cKDTree([[4.0, 0.0]]))
        self.assertEqual(limit, 0)
        self.assertTrue(2.0 < length < 2.4)
        self.assertTrue(
            np.all(np.linalg.norm(np.diff(centers, axis=0), axis=1) < radii[1:] + radii[:-1])
        )
