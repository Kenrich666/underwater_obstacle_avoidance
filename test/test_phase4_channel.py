import json
import math
import unittest

import numpy as np

from uoa_core.evidence_map import EvidenceMap
from uoa_core.guidance import guide
from uoa_core.local_channel import build_channels
from uoa_core.rolling_trajectory import RolloutModel, choose_trajectory
from uoa_core.semantic_mapping import FrameEvidence, Grid


class Phase4Tests(unittest.TestCase):
    def setUp(self):
        self.m = EvidenceMap(Grid(-3.,-3.25,.25,48,26,-.2,.2),.25,.5)
        blank = np.zeros_like(self.m.p,dtype=bool)
        self.m.update(1., FrameEvidence(blank,~blank,None,{}),[0.,0.])
        self.m.p[10:15,24:28] = .8
        self.xy = (0.,0.)
        self.model = RolloutModel(.8,.6,1.,1.,.8,.1,1.,1.,.25,.1)

    def guidance(self):
        return guide(self.m,1.,self.xy,(6.,0.),.6,6.5,'phase4',limit=2)

    def channels(self):
        return build_channels(self.m,1.,self.xy,self.guidance(),6.)

    def test_two_passages_and_first_cut(self):
        # Observation confidence stays high on both sides; only F changes.
        self.m.f[14:,20:27] = 0.
        r = self.channels()
        cut,clear = sorted(r['channels'],key=lambda c:c['length'])
        self.assertIsNone(clear['truncation'])
        fail = cut['truncation']
        self.assertEqual(fail['limiting'],'OBSERVATION')
        # Invalid rectangle starts at world (2., .25). Independently compute
        # distance to the rectangle from the final valid and first failed disk.
        for d in (cut['disks'][-1],fail):
            x,y = d['xy']
            expected = math.hypot(max(0.,2.-x,x-3.75),max(0.,.25-y))-.5
            self.assertAlmostEqual(d['margins']['OBSERVATION'], expected)
        self.assertGreaterEqual(cut['disks'][-1]['radius'],.0625)
        self.assertLess(fail['radius'],.0625)
        self.assertTrue(all(math.dist(a['xy'],b['xy']) < a['radius']+b['radius']
                            for a,b in zip(clear['disks'],clear['disks'][1:])))

    def test_both_blocked_and_stale(self):
        self.m.f.fill(0.)
        channels = self.channels()
        self.assertTrue(all(c['length']==0 for c in channels['channels']))
        r = choose_trajectory(self.m,1.,self.xy,1.,0.,0.,0.,channels,self.model)
        self.assertIsNone(r['selected'])
        self.assertEqual(r['fallback']['reason'],'FREE_UNCONFIRMED')
        self.assertIn('PREDICTION_INPUT_INVALID',choose_trajectory(
            self.m,1.5,self.xy,1.,0.,0.,0.,channels,self.model)['reasons'])

    def test_empty_map_straight_braking(self):
        self.m.p.fill(0.)
        channels = self.channels()
        r = choose_trajectory(self.m,1.,self.xy,1.,0.,.8,0.,channels,self.model)
        selected = r['attempts'][r['selected']]
        self.assertEqual(selected['target'],[.8,0.])
        self.assertAlmostEqual(selected['stop_end'][0], .8*1.1+.8**2/(2*.8))
        self.assertEqual(selected['stop_end'][3:],[0.,0.])
        json.dumps(r,allow_nan=False)

    def test_turning_brake_footprint(self):
        # The arc centerline stays below y=.75, the radius-.5 body hits the wall.
        self.xy = (.0,.21)
        self.m.p.fill(0.)
        self.m.p[16:,12:22] = .8
        r = choose_trajectory(self.m,1.,self.xy,1.,.2,.8,.6,self.channels(),self.model)
        self.assertEqual(r['fallback']['reason'],'PERSISTENT_OBSTACLE')
        self.assertIsNone(r['selected'])

    def test_take_observed_branch_then_brake_when_both_close(self):
        self.xy = (.8,0.)
        self.m.f[14:,20:27] = 0.
        def decide():
            ch = self.channels()
            r = choose_trajectory(self.m,1.,self.xy,1.,-.7,.7,0.,ch,self.model)
            return ch,r
        ch,r = decide()
        selected = r['attempts'][r['selected']]
        self.assertEqual(selected['branch_id'],ch['channels'][1]['branch_id'])
        self.assertTrue(all(not a['passed'] for a in r['attempts']
                            if a['branch_id']==ch['channels'][0]['branch_id']))
        self.assertEqual(json.dumps(r),json.dumps(decide()[1]))
        self.m.f[:14,19:27] = 0.
        ch,r = decide()
        self.assertIsNone(r['selected'])
        self.assertTrue(r['fallback']['passed'])
        self.assertEqual(r['fallback']['stop_end'][3:],[0.,0.])

    def test_changed_map_and_drift(self):
        guidance = self.guidance()
        self.m.p[0,0] = 1.
        self.assertEqual(build_channels(self.m,1.,self.xy,guidance,3.)['reasons'],
                         ['GUIDANCE_MAP_CHANGED'])
        r = choose_trajectory(self.m,1.,self.xy,1.,0.,.7,0.,self.channels(),self.model,lateral=.3)
        self.assertEqual(r['reasons'],['LATERAL_DRIFT_OUT_OF_BOUNDS'])

    def test_rolling_passage_with_independent_plant(self):
        # A fixed known navigation field is supplied afresh every cycle. The
        # plant integrates controls separately from the planner's predictor.
        self.m.f[14:,20:27] = 0.
        x,y,yaw,v,w = .75,0.,-.7,.7,0.
        previous = None
        trajectory = [(x,y)]
        min_clearance = math.inf
        for decision in range(55):
            now = 1.+decision*.25
            self.m.stamp = now
            xy = (x,y)
            guidance = guide(self.m,now,xy,(6.,0.),.6,6.5,'fixed-field',limit=2,previous=previous)
            previous = guidance
            channels = build_channels(self.m,now,xy,guidance,6.)
            report = choose_trajectory(self.m,now,xy,now,yaw,v,w,channels,self.model)
            if 'START_IN_GOAL_SET' in guidance['reasons']:
                self.assertTrue(report['fallback']['passed'])
                actions = [(v,w,10), (0.,0.,150)]
            else:
                self.assertIsNotNone(report['selected'],(decision,xy))
                tv,tw = report['attempts'][report['selected']]['target']
                actions = [(tv,tw,25)]
            for tv,tw,steps in actions:
                for _ in range(steps):
                    dv = min(.01,max(-.008,tv-v))
                    dw = min(.01,max(-.01,tw-w))
                    x += .01*(v+dv/2)*math.cos(yaw+.005*w)
                    y += .01*(v+dv/2)*math.sin(yaw+.005*w)
                    yaw += .01*(w+dw/2)
                    v,w = v+dv,w+dw
                    for xmin,xmax,ymin,ymax in [(3.,4.,-.75,.5),(2.,3.75,.25,3.25)]:
                        dist = math.hypot(max(xmin-x,0.,x-xmax),max(ymin-y,0.,y-ymax))
                        min_clearance = min(min_clearance,dist-.5)
                    trajectory.append((x,y))
            if len(actions)>1:
                break
        self.assertLess(math.dist((x,y),(6.,0.)),.6)
        self.assertEqual((v,w),(0.,0.))
        self.assertGreater(min_clearance,0.)
        self.drive_result = dict(decisions=decision+1, final=[x,y], clearance=min_clearance,
                                 trajectory=trajectory)

    def test_free_evidence_expires_only_during_braking(self):
        self.m.p.fill(0.)
        # At now every cell is qualified. A cell currently in the footprint
        # loses its O qualification in 0.15 s. It is still occupied at 0.2 s.
        self.m.o[13,12] = .25*math.exp(.15/(120*self.m.ts))
        channels = self.channels()
        r = choose_trajectory(self.m,1.,self.xy,1.,0.,.6,0.,channels,self.model)
        self.assertEqual(r['fallback']['reason'],'OBSERVATION_EXPIRED')
        self.assertEqual(r['fallback']['cell'],[13,12])
        self.assertGreater(r['fallback']['checked_at'],.15)
        self.assertIsNone(r['selected'])
