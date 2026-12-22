"""Checks for the experiment boundary and the evidence-map variant."""

import unittest

import numpy as np

from ideal_navigation import ping
from layouts import mission_start, walls
from replay_maps import Counts, Odds
from sonar_truth import ray_ranges, visible
from uoa_core.navigation import sonar_hits
from uoa_core.research_map import Survey
from uoa_core.semantic_mapping import FrameEvidence


class StudyTests(unittest.TestCase):
    def test_time_origin_ignores_transient_scan_before_depth(self):
        rows = [{"mode": m} for m in ["SCAN", "DEPTH", "WAIT_SONAR", "SCAN", "TRACK", "DEPTH"]]
        self.assertEqual(mission_start(rows), 3)

    def test_rays_and_occlusion(self):
        box = np.array([[4.0, -1], [5.0, -1], [5.0, 1], [4.0, 1]])
        rays = np.array([[1.0, 0], [0.0, 1], [-1.0, 0]])
        self.assertEqual(
            ray_ranges([box + [1, 0], box], [0, 0], rays).tolist(), [4.0, np.inf, np.inf]
        )
        xy = np.zeros(2)
        frame = ping([box], xy, 0)
        self.assertTrue(np.allclose(sonar_hits(*frame)[:, 0], 4, atol=0.013))
        grid = Survey(-76)
        grid.move(xy)
        surface, clear = visible(grid, [box], frame[3], frame[4], frame[2])
        self.assertTrue(surface[80, 96])
        self.assertTrue(clear[80, 94])
        self.assertFalse(clear[80, 96:].any())
        self.assertFalse(surface[80, 97:].any())

    def test_same_input_and_rolling_odds(self):
        a, b = Survey(-76), Survey(-76)
        odds = Odds()
        for t, x in enumerate([0.0, 3.0, 0.0]):
            pos = np.array([x, 0])
            frame = list(ping([], pos, 0))
            if not t:
                frame[0][200, 256] = 80
            a.observe(t, pos, *frame)
            obs = b.project(pos, *frame)
            b.core.update(t, obs, frame[3][:2])
            for key in ("s", "p", "o", "c", "f"):
                np.testing.assert_array_equal(getattr(a.core, key), getattr(b.core, key))
            obs.free.fill(False)
            hit, _ = odds.update(t, b, obs)
            self.assertTrue(hit[80, 105 - int(4 * x)])
            self.assertEqual(hit.sum(), 1)

    def test_counter_delay_and_reacquisition(self):
        grid = Survey(-76, clear_after=3)
        grid.move(np.zeros(2))

        def update(t, hit):
            mask = np.zeros_like(grid.hits)
            mask[80, 100] = True
            empty = np.zeros_like(mask)
            obs = FrameEvidence(mask if hit else empty, empty if hit else mask, None, {})
            grid.core.update(t, obs, np.zeros(2))
            return grid.core.f[80, 100] >= 0.5

        self.assertFalse(update(0.2, True))
        self.assertFalse(update(0.4, False))
        self.assertFalse(update(0.6, False))
        self.assertFalse(update(0.8, True))
        self.assertFalse(update(1.0, False))
        self.assertFalse(update(1.6, False))  # gap resets the streak
        self.assertFalse(update(1.8, False))
        self.assertTrue(update(2.0, False))

    def test_counts_exclude_unknown_without_counting_it_as_free(self):
        counts = Counts()
        tr = np.array([True, True, True, False])
        hit = np.array([True, False, False, True])
        counts.add(tr, ~tr, hit, np.array([False, False, True, False]), 0.001)
        scores = counts.summary()
        self.assertEqual(scores["recall"], 0.33333)
        self.assertEqual(scores["false_free"], 0.33333)
        self.assertEqual(scores["precision"], 0.5)
        self.assertEqual(scores["f1"], 0.4)

    def test_holdout_clear_spawn(self):
        for name in ("study_bend", "study_pair", "study_fork", "study_turn"):
            ranges = ray_ranges(list(walls(name)), [40, -10], np.array([[-1.0, 0]]))
            self.assertGreater(ranges[0], 2.35)

    def test_pre_pid_track_and_depth_recovery(self):
        modes = ["TRACK", "DEPTH", "WAIT_SONAR", "TRACK", "DEPTH", "TRACK"]
        times = [1, 2, 27, 29, 50, 55]
        self.assertEqual(mission_start([dict(mode=m, time=t) for m, t in zip(modes, times)]), 3)

    def test_unavailable_physics_contacts_not_treated_as_zero(self):
        from tempfile import TemporaryDirectory
        from compare_study import Path, contact_count

        with TemporaryDirectory() as folder:
            path = Path(folder) / "scene.contacts"
            self.assertIsNone(contact_count(path, 0, 0.01))
            path.write_text(
                "time {\n  sec: 0\n  nsec: 0\n}\ntime {\n  sec: 0\n  nsec: 2000000\n}\n"
            )
            self.assertIsNone(contact_count(path, 0, 0.01))
            self.assertEqual(contact_count(path, 0, 0.002), 0)
            path.write_text("contact {\n}\n" + path.read_text())
            self.assertEqual(contact_count(path, 0, 0.002), 1)

    def test_isolated_false_hit_recovery(self):
        for n in (1, 2, 3):
            grid = Survey(-76, clear_after=n)
            grid.move(np.zeros(2))
            mask = np.zeros_like(grid.hits)
            mask[80, 100] = True
            blank = np.zeros_like(mask)
            grid.core.update(0.0, FrameEvidence(mask, blank, None, {}), np.zeros(2))
            for i in range(1, n + 1):
                grid.core.update(0.2 * i, FrameEvidence(blank, mask, None, {}), np.zeros(2))
                state = grid.core.evaluate(0.2 * i, np.zeros(2))
                self.assertEqual(state["R"][80, 100] >= 0.55, i < n)

    def test_guard_holds_recent_wall_but_keeps_new_hit_and_expires(self):
        grid = Survey(-76, guard_returns=True)
        grid.move([0, 0])
        wall = np.zeros_like(grid.hits)
        wall[80:84, 100] = True
        blank = np.zeros_like(wall)
        grid.fuse(0, FrameEvidence(wall, blank, None, {}), [0, 0])
        grid.move([3, 0])
        wall = np.roll(wall, -12, axis=1)
        single = np.zeros_like(wall)
        single[75, 91] = True
        obs = FrameEvidence(single, wall, None, {})
        for t in [0.2, 0.4, 0.6]:
            self.assertFalse(grid.fuse(t, obs, [3, 0]).free.any())
        self.assertEqual(grid.guarded, 3)
        self.assertEqual(obs.free.sum(), 4)
        self.assertTrue((grid.core.s[wall | single] > 0.55).all())
        self.assertFalse(grid.core.f[wall].any())
        self.assertTrue((grid.core.o[wall] < 0.865).all())
        grid.fuse(2.0, obs, [3, 0])
        self.assertTrue((grid.core.f[wall] >= 0.5).all())

    def test_guard_does_not_lock_empty_start_or_isolated_echo(self):
        grid = Survey(-76, guard_returns=True)
        xy = np.zeros(2)
        frame = ping([], xy, 0)
        grid.observe(0, xy, *frame)
        self.assertGreater(grid.core.f[80, 105], 0.5)
        frame[0][200, 256] = 80
        grid.observe(0.2, xy, *frame)
        self.assertTrue(grid.hits.any())
        grid.observe(0.4, xy, *ping([], xy, 0))
        self.assertFalse(grid.hits.any())
        self.assertEqual(grid.guarded, 0)

    def test_near_peak_preserves_free_ray_cut_and_narrow_hits(self):
        xy = np.zeros(2)
        frame = ping([], xy, 0)
        frame[0][15:36, 256] = 60
        frame[0][34, 256] = 255
        frame[0][18, 180] = 70
        raw = sonar_hits(*frame)
        corrected = sonar_hits(*frame, near_peak=True)
        np.testing.assert_array_equal(raw[0], corrected[0])
        self.assertAlmostEqual(np.linalg.norm(corrected[1] - frame[3][:2]), 0.85)
        before = Survey(-76).project(xy, *frame)
        after = Survey(-76, near_peak=True).project(xy, *frame)
        self.assertFalse((after.free & ~before.free).any())
        self.assertFalse((after.free & after.hit).any())

    def test_offset_gate_recovery(self):
        from ideal_navigation import trial

        result = trial("funnel", "candidate", yaw=3.1, shift=-0.795)
        self.assertEqual(result["status"], "reached")
        self.assertGreater(result["rescans"], 0)
        self.assertGreater(result["gap"], Survey.radius)
        self.assertLess(result["modes"]["TURN"], 100)
