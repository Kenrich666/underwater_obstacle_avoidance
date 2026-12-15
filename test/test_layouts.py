"""Geometry and recording checks for the short Gazebo experiments."""
import unittest

import numpy as np
from layouts import NAMES, distances, summarize, walls


class LayoutTests(unittest.TestCase):
    def test_endpoints(self):
        for name in NAMES:
            polygons = list(walls(name))
            self.assertEqual(bool(polygons), name != "open_water")
            for polygon in polygons:
                gap = distances(np.array([[40, -10], [8, -10]]), polygon)
                self.assertGreater(gap.min(), 2.35, name)

    def test_gate_half_widths(self):
        for name, width in (("wide", 8), ("gate", 5)):
            for polygon in walls(name):
                self.assertAlmostEqual(distances(np.array([[24, -10]]), polygon)[0], width / 2)

    def test_include_scan_stop_at_arrival(self):
        rows = [dict(time=t, mode=m, target=[8, -10], position=[x, -10, -76])
                for t, m, x in [(0, "DEPTH", 40), (2, "SCAN", 40), (6, "TRACK", 24),
                                (60, "ARRIVED", 8), (61, "ARRIVED", 8)]]
        metrics = summarize(rows, list(walls("gate")))[0]
        self.assertEqual(metrics, dict(time=58, scan=4, length=32, status="arrived",
                                       error=0, gap=2.5))
        self.assertEqual(summarize(rows[:3], [])[0]["status"], "incomplete")
        rows[2]["time"] = 113
        self.assertEqual(summarize(rows[:3], [])[0]["status"], "timeout")

    def test_endurance(self):
        from evaluate_endurance import segments

        boxes = list(walls("endurance"))
        self.assertEqual(len(boxes), 20)
        for polygon in boxes:
            self.assertGreater(distances(np.array([[40, -10], [-140, -10]]), polygon).min(), 2.35)
        # A temporary return across an earlier cut must not duplicate time or distance.
        x = np.array([40, 12, 13, -22, -50, -85, -110, -140])
        parts = list(segments(x))
        self.assertEqual(len(parts), 6)
        self.assertEqual(sum(len(x[p]) - 1 for p in parts), len(x) - 1)
