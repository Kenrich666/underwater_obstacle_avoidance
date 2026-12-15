import json
import math
import unittest

import numpy as np

from uoa_core.guidance import guide
from uoa_core.semantic_mapping import FrameEvidence, Grid
from uoa_core.evidence_map import EvidenceMap
from uoa_core.shared_safety import StopModel, assess_straight


class GuidanceTests(unittest.TestCase):
    def setUp(self):
        self.map = EvidenceMap(Grid(-3.,-3.25,.25,48,26,-.2,.2),.25,.5)
        hit = np.zeros(self.map.p.shape,dtype=bool)
        self.map.update(1., FrameEvidence(hit,~hit,None,{}), [0.,0.])
        self.map.p[11:15,24:28] = .8

    def plan(self, **changes):
        args = dict(now=1.,xy=(0.,0.),goal=(6.,0.),tolerance=.12,half_width=6.5,context='scene1')
        return guide(self.map, **dict(args, **changes))

    def test_both_sides_and_replay(self):
        report = self.plan()
        ys = [min(p[1] for p in b['path']) for b in report['branches']]
        self.assertLess(min(ys),-.75)
        self.assertTrue(any(max(p[1] for p in b['path']) > .75 for b in report['branches']))
        self.assertEqual(json.dumps(report,allow_nan=False),json.dumps(self.plan(),allow_nan=False))
        shifted = self.plan(xy=(.03,0.),previous=json.loads(json.dumps(report)))
        self.assertTrue({b['id'] for b in report['branches']} & {b['id'] for b in shifted['branches']})
        # Independent point-to-square geometry on every segment, including terminal links.
        for b in report['branches']:
            self.assertLessEqual(math.dist(b['endpoint'],(6.,0.)),.120001)
            for p,q in zip(b['path'],b['path'][1:]):
                for x,y in np.linspace(p,q,21):
                    self.assertGreater(math.hypot(max(3-x,0,x-4),max(-.5-y,0,y-.5)),.5)

    def test_unknown_is_guidance_only(self):
        self.map.o.fill(0.)
        self.map.f.fill(0.)
        p = self.map.p.copy()
        r = self.plan()
        self.assertAlmostEqual(r['branches'][0]['near_unknown'],1.)
        self.assertIn('FREE_INSUFFICIENT',assess_straight(self.map,1.,1.,(0.,0.),0.,.4,
                                                         StopModel(.1,.1,.5))['reasons'])
        np.testing.assert_array_equal(self.map.p,p)

    def test_narrow_gate_and_goal_tolerance(self):
        self.map.p[:,25] = .8
        self.map.p[12:14,25] = 0.
        r = self.plan()
        self.assertIn('GOAL_UNREACHABLE_IN_GRAPH',r['reasons'])
        self.assertTrue(all(b['endpoint_kind']=='SEARCH_BOUNDARY' and b['endpoint'][0]<3.25
                            for b in r['branches']))
        self.map.p.fill(0.)
        self.map.p[13,36] = .8
        r = self.plan(tolerance=1.)
        self.assertIn('GOAL_CENTER_BLOCKED',r['reasons'])
        self.assertEqual(r['branches'][0]['endpoint_kind'],'GOAL_SET')

    def test_input_scope(self):
        self.assertEqual(self.plan(now=2.)['reasons'],['MAP_TIME_INVALID'])
        self.assertIn('GOAL_OUTSIDE_WINDOW',self.plan(half_width=2.)['reasons'])
        self.assertIn('START_FOOTPRINT_BLOCKED',self.plan(xy=(3.5,0.))['reasons'])

    def test_round_corner_agreement(self):
        # The closest instant is the start. Disk clearance sqrt(.4²+.4²)-.5 > 0.
        r = assess_straight(self.map,1.,1.,(2.6,-.9),math.pi,.25,StopModel(.1,.1,.5))
        self.assertEqual(r['action'],'PASS')
        self.assertTrue(self.plan(xy=(2.6,-.9))['branches'])

    def test_same_side_goal_samples_do_not_hide_alternative(self):
        self.map.p[10,24:28] = .8
        r = self.plan(tolerance=.6,limit=2)
        self.assertEqual(len(r['branches']),2)
        self.assertTrue(any(min(y for x,y in b['path']) < -.75 for b in r['branches']))
        self.assertTrue(any(max(y for x,y in b['path']) > .75 for b in r['branches']))

    def test_unknown_side_is_downranked_and_context_does_not_leak(self):
        self.map.o[:13,:] = 0.
        r = self.plan(limit=2)
        a,b = r['branches']
        self.assertGreater(max(y for x,y in a['path']),.75)
        self.assertLess(a['terms']['unknown'],b['terms']['unknown'])
        self.assertNotEqual(a['id'],b['id'])
        changed = self.plan(limit=2,previous=r,context='new-goal')
        self.assertFalse({v['id'] for v in r['branches']} & {v['id'] for v in changed['branches']})

    def test_mid_edge_contact_with_clear_endpoints(self):
        from uoa_core.guidance import _Space
        g = self.map.grid
        space = _Space(g,self.map.radius,self.map.p>=.7,1-self.map.o)
        # Segment passing across the lower left rounded corner of the wall.
        p,q = (2.495,-.64),(2.86,-1.005)
        self.assertTrue(space.allowed(p) and space.allowed(q))
        self.assertIsNone(space.edge(p,q))

    def test_independent_pings_to_confirmed_wall_to_paths(self):
        from test_phase1_mapping import ping
        from uoa_core.semantic_mapping import Calibration, convert_frame
        grid = Grid(-2.,-4.,.25,44,32,-.05,.05)
        mapping = EvidenceMap(grid,.25,.5)
        angles = np.linspace(-.8,.8,121)
        ranges = np.arange(1,101)*.1
        reports = []
        for stamp,y in [(1.,-.3),(1.25,0.),(1.5,.3)]:
            data = np.zeros((100,len(angles)),np.uint8)
            # Known 1 m panel at x=3 and a reflecting back wall at x=8.
            wall_x = np.where(abs(y+3*np.tan(angles)) <= .5,3.,8.)
            first = np.searchsorted(ranges,wall_x/np.cos(angles))
            for b,k in enumerate(first):
                data[k:k+2,b] = 200
            a = ping(data,angles,ranges.tolist())
            a['stamp'] = a['sensor_pose']['stamp'] = stamp
            a['sensor_pose']['position'][1] = y
            frame = convert_frame(a,grid,Calibration(.1,10.,150,.15,.05,.009,.3,True),
                                  motion_verified=True)
            mapping.update(stamp,frame,(0.,y))
            reports.append(guide(mapping,stamp,(0.,y),(5.,0.),.25,5.5,'three-pings',limit=2,
                                 previous=reports[-1] if reports else None))
        self.assertTrue((mapping.p[:,19:22] >= .7).any())
        self.assertEqual(len(reports[-1]['branches']),2)
        for b in reports[-1]['branches']:
            for p,q in zip(b['path'],b['path'][1:]):
                for x,y in np.linspace(p,q,21):
                    self.assertGreater(math.hypot(x-3.,max(0.,abs(y)-.5)),.5)
