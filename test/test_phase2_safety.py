import math
import unittest

import numpy as np

from uoa_core.evidence_map import EvidenceMap
from uoa_core.semantic_mapping import FrameEvidence, Grid
from uoa_core.shared_safety import StopModel, assess_straight


class StraightStopTests(unittest.TestCase):
    def setUp(self):
        self.map = EvidenceMap(Grid(0., 0., .25, 40, 16, -.1, .1), .25, .5)
        shape = self.map.s.shape
        self.hit = np.zeros(shape, dtype=bool)
        self.map.update(10., FrameEvidence(self.hit, ~self.hit, None, {}), [2., 2.])
        self.model = StopModel(.25, .25, 1., .1)

    def assess(self, **changes):
        args = dict(now=10., pose_stamp=10., xy=(2., 2.), heading=0., speed=1., model=self.model)
        return assess_straight(self.map, **dict(args, **changes))

    def test_clear_and_boundary(self):
        result = self.assess()
        self.assertEqual(result['action'], 'PASS')
        self.assertAlmostEqual(result['required_distance'], 1.1)
        self.assertAlmostEqual(result['margin'], 6.4)
        self.assertAlmostEqual(result['stopping_time'], 1.5)
        self.assertIn('MAP_BOUNDARY', self.assess(xy=(9., 2.))['reasons'])

    def test_structural_and_sonar_hazard(self):
        self.map.p[8,14] = .75
        result = self.assess()
        self.assertEqual(result['action'], 'BRAKE')
        self.assertEqual(result['limits'][0]['cell'], (8,14))
        self.assertAlmostEqual(result['limits'][0]['distance'], 1.)
        self.assertAlmostEqual(result['margin'], -.1)
        self.map.p.fill(0.)
        self.hit[8,14] = True
        self.map.update(10.25, FrameEvidence(self.hit, ~self.hit, None, {}, self.hit), [2.,2.])
        result = self.assess(now=10.25, pose_stamp=10.25)
        self.assertIn('IMMEDIATE_RISK', result['reasons'])
        self.map.update(10.65, FrameEvidence(self.hit, ~self.hit, None, {}), [2.,2.])
        result = self.assess(now=10.65, pose_stamp=10.65)
        self.assertNotIn('IMMEDIATE_RISK', result['reasons'])

    def test_unknown_and_expiry(self):
        self.map.f[8,13] = self.map.o[8,13] = 0.
        self.assertEqual(self.assess()['reasons'], ['FREE_INSUFFICIENT', 'OBSERVATION_INSUFFICIENT'])
        self.map.f[8,13] = .5*math.exp(.75/30)
        self.map.o[8,13] = 1.
        self.assertEqual(self.assess()['reasons'], ['FREE_INSUFFICIENT'])
        self.map.f[8,13] = 1.
        self.map.o[8,13] = .25*math.exp(.75/30)
        self.assertEqual(self.assess()['reasons'], ['OBSERVATION_INSUFFICIENT'])
        self.map.o[8,13] = 1.
        # A trailing cell is touched only at departure. Its expiry after
        # departure must not invalidate the remainder of the maneuver.
        self.map.f[8,5] = .501
        self.assertEqual(self.assess()['action'], 'PASS')

    def test_input_loss_and_skew(self):
        for changes, reason in [({'now':10.5,'pose_stamp':10.5},'SONAR_TIME_INVALID'),
                                ({'pose_stamp':9.75},'POSE_TIME_INVALID'),
                                ({'now':10.25,'pose_stamp':10.25},'CROSS_SOURCE_SKEW')]:
            moving = self.assess(**changes)
            self.assertIn(reason, moving['reasons'])
            self.assertEqual(moving['action'], 'BRAKE')
            self.assertEqual(self.assess(speed=0., **changes)['action'], 'HOLD')
        self.assertEqual(self.assess(pose_stamp=None)['action'], 'BRAKE')
