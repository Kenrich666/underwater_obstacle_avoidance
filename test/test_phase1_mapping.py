import base64
import math
import unittest
from dataclasses import replace

import numpy as np

from uoa_core.evidence_map import EvidenceMap
from uoa_core.runtime import PROFILE
from uoa_core.semantic_mapping import Calibration, FrameEvidence, Grid, convert_frame


def ping(image, angles, ranges=None):
    n, beams = image.shape
    return dict(source='sonar', errors=[], stamp=1.,
                frame='blueview_p900_forward_sonar_optical_link',
                sonar=dict(profile=PROFILE, beams=beams,
                           directions=[[math.cos(a), math.sin(a), 0.] for a in angles],
                           ranges=list(range(1, n+1)) if ranges is None else ranges,
                           intensity_u8_base64=base64.b64encode(image.tobytes()).decode()),
                sensor_pose=dict(stamp=1., frame='blueview_p900_link',
                                 quaternion=[0., 0., 0., 1.], position=[0., 0., 0.]))


class Mapping(unittest.TestCase):
    grid = Grid(0., -.25, .5, 25, 1, -.05, .05)
    cal = Calibration(.5, 12., 150, 1.5, .1, .3, .3, True)

    def setUp(self):
        self.image = np.zeros((12, 3), dtype=np.uint8)
        self.image[6:8] = 200
        self.angles = [-.2, 0., .2]

    def convert(self, arrival=None, grid=None, calibration=None):
        if arrival is None:
            arrival = ping(self.image, self.angles)
        return convert_frame(arrival, grid or self.grid, calibration or self.cal,
                             motion_verified=True)

    def test_wall_shadow_and_order(self):
        result = self.convert()
        self.assertTrue(result.free[0, 7])
        self.assertTrue(result.hit[0, 14])
        self.assertTrue(result.continuous_hit[0, 14])
        self.assertFalse(result.observed[0, 20])
        self.assertFalse((result.hit & result.free).any())
        self.assertFalse(self.convert(calibration=replace(self.cal, allow_free=False)).free.any())
        self.image[:, 2] = 0
        self.image[2:4, 2] = 250
        reference = []
        for b in range(3):
            active = [v >= self.cal.threshold for v in self.image[:, b]]
            reference.append(next((k for k in range(11) if active[k] and active[k+1]), -1))
        a = self.convert()
        b = self.convert(ping(self.image[:, ::-1], self.angles[::-1]))
        np.testing.assert_array_equal(a.bins[:, 0], reference)
        np.testing.assert_array_equal(a.free, b.free)
        np.testing.assert_array_equal(a.hit, b.hit)

    def test_suspect_miss_and_geometry(self):
        self.image[2, :] = 200
        self.assertFalse(self.convert().free[0, 7])
        self.image[:] = 0
        self.assertFalse(self.convert().observed.any())
        self.image[6:8] = 200
        row = ping(self.image, self.angles)
        row['sensor_pose']['position'] = [-4., 1., 0.]
        row['sensor_pose']['quaternion'] = [0., 0., math.sin(math.pi/4), math.cos(math.pi/4)]
        rotated = self.convert(row, Grid(-4.25, 1., .5, 1, 25, -.05, .05))
        np.testing.assert_array_equal(rotated.hit.T, self.convert().hit)
        row['sensor_pose']['quaternion'] = [0., math.sin(.75), 0., math.cos(.75)]
        self.assertFalse(self.convert(row).free.any())
        self.assertFalse(self.convert(grid=replace(self.grid, z_min=-5., z_max=5.)).free.any())

    def test_angular_union(self):
        angles = [-.09, .09, .9]
        row = ping(self.image, angles)
        for width, expected in [(0.10, True), (.08, False)]:
            frame = self.convert(row, calibration=replace(self.cal, az_half_width=width))
            self.assertEqual(frame.free[0, 7], expected)

    def test_rejections(self):
        row = ping(self.image, self.angles)
        with self.assertRaisesRegex(ValueError, 'MOTION'):
            convert_frame(row, self.grid, self.cal, motion_verified=False)
        row['sensor_pose']['stamp'] += .1
        with self.assertRaisesRegex(ValueError, 'INPUT_INCONSISTENT'):
            self.convert(row)

    def test_recursive_evidence(self):
        grid = replace(self.grid, width=1)
        m = EvidenceMap(grid, 1., 1.)
        def evidence(hit, free):
            return FrameEvidence(np.array([[hit]]), np.array([[free]]), None, {})
        wall = evidence(True, False)
        through = evidence(False, True)
        m.update(1., wall, [0, 0])
        self.assertAlmostEqual(m.s.item(), 1-math.exp(-2))
        for t in [2., 3.]:
            m.update(t, wall, [0, 0])
        self.assertEqual(m.p.item(), 0.)
        m.update(4., wall, [1, 0])
        self.assertEqual(m.p.item(), .75)
        q = m.evaluate(100., [0., 0.])
        self.assertGreaterEqual(q['Q'].item(), .75)
        self.assertLess(q['O'].item(), m.o.item())
        for t in [4., 2.]:
            with self.assertRaises(ValueError):
                m.update(t, through, [0, 0])
        for t in [5., 6.]:
            m.update(t, through, [0, 0])
        self.assertEqual(m.p.item(), .75)
        m.update(7., through, [0, 0])
        self.assertLess(m.p.item(), .7)

    def test_v3_cli_footer_and_motion(self):
        import json
        from pathlib import Path
        import subprocess
        import sys
        import tempfile
        import yaml
        from dataclasses import asdict
        from uoa_core.runtime import Monitor

        root = Path(__file__).resolve().parents[1]
        params = yaml.safe_load((root/'config/fixed_depth_2d_phase0.yaml').read_text())
        row = ping(self.image, self.angles)
        report = Monitor(params).step(1.01, [row])
        lines = [dict(schema='uoa.phase0.record.v3', parameters=params),
                 dict(time=1.01, arrivals=[row], clock_stalled=False, system_events=[], report=report),
                 dict(footer=True, complete=True, dropped=0, records=1)]
        config = dict(grid=asdict(self.grid), calibration=asdict(self.cal), radius=1.,
                      ping_interval=.25)
        with tempfile.TemporaryDirectory() as directory:
            record, conf, out = [Path(directory)/name for name in ('in','config','out')]
            cmd = [sys.executable, str(root/'scripts/phase1_replay.py'), '--record', str(record),
                   '--config', str(conf), '--output', str(out)]
            record.write_text(''.join(json.dumps(v)+'\n' for v in lines))
            for expected in [0, 1]:
                conf.write_text(yaml.safe_dump(config))
                result = subprocess.run(cmd, check=True, capture_output=True, text=True)
                self.assertEqual(json.loads(result.stdout)['accepted'], expected)
                self.assertTrue(json.loads(out.read_text().splitlines()[-1])['footer'])
                out.unlink()
                config['verified_pings'] = [[0, 1.]]
            record.write_text(''.join(json.dumps(v)+'\n' for v in lines[:-1]))
            result = subprocess.run(cmd, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('MISSING_FOOTER', result.stderr)
            self.assertNotIn('"footer": true', out.read_text())

    def test_scalar_wall_oracle(self):
        # Axis-aligned single broad beam. Independently intersect each candidate
        # sphere's radial and angular intervals using scalar math.
        angles = [0.]
        grid = Grid(-2., -3., .25, 64, 24, -.1, .1)
        self.image[:] = 0
        self.image[6:8] = 200
        result = self.convert(ping(self.image[:, :1].copy(), angles), grid)
        radius = math.sqrt(2*(grid.step/2)**2 + .1**2)
        for row in range(grid.height):
            for col in range(grid.width):
                x = grid.x + (col+.5)*grid.step
                y = grid.y + (row+.5)*grid.step
                r = math.hypot(x, y)
                margin = math.asin(min(1., radius/r))
                bearing = abs(math.atan2(y, x))
                hit = (bearing-margin <= .3 and r+radius >= 6.4 and r-radius <= 8.6)
                free = (bearing+margin <= .3 and margin <= .3 and
                        r-radius >= .6 and r+radius < 6.4)
                self.assertEqual(hit, result.hit[row, col])
                self.assertEqual(free, result.free[row, col])
