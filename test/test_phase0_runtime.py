import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from uoa_core.runtime import Monitor, decode_sonar

class RuntimeTests(unittest.TestCase):
    def test_accumulated_directions_and_layout(self):
        directions=[[1.,0.,0.],[0.,1.,0.]]
        r=decode_sonar(2,directions*3,[1.,2.],bytes([1,2,3,4]),0)
        self.assertEqual(r['accumulated_blocks'],3)
        import base64
        self.assertEqual(list(base64.b64decode(r['intensity_u8_base64'])),[1,2,3,4])
        with self.assertRaises(ValueError):
            decode_sonar(2,directions+directions[::-1],[1.,2.],bytes(4),0)
    def test_rejection_does_not_replace_last_valid_input(self):
        m=Monitor(dict(max_odom_age=.2,max_sonar_age=.3,max_cross_source_skew=.2))
        arrivals=[dict(source=s,stamp=1.,errors=[]) for s in ('odom','sonar')]
        self.assertTrue(m.step(1.,arrivals)['input_ready'])
        r=m.step(1.1,[dict(source='sonar',stamp=1.,errors=[])])
        self.assertEqual(r['events'][0]['reason'],'DUPLICATE')
        r=m.step(1.2,[dict(source='sonar',stamp=.9,errors=[])])
        self.assertEqual(r['events'][0]['reason'],'OUT_OF_ORDER')
        self.assertEqual(r['states']['sonar']['stamp'],1.)
        self.assertFalse(m.step(2.,[])['input_ready'])
        self.assertFalse(m.step(.5,[])['motion_allowed'])
        self.assertIsNone(m.latest.get('sonar'))
    def test_goal_lifecycle(self):
        m=Monitor(dict(max_odom_age=.2,max_sonar_age=.3,max_cross_source_skew=.2))
        goal=dict(goal_id='g1',frame_id='world',center_xy=[1.,2.],r_success=.5,r_arrival=1.)
        a=m.step(1.,[dict(source='goal',goal=goal)])
        self.assertEqual(a['events'][0]['reason'],'GOAL_ACTIVATED')
        b=m.step(2.,[dict(source='goal',goal=goal)])
        self.assertEqual(b['context_id'],a['context_id'])
        self.assertEqual(b['events'],[])
        c=m.step(3.,[dict(source='cancel',goal_id='g1')])
        self.assertIsNone(c['goal'])
        self.assertNotEqual(c['context_id'],a['context_id'])

    def test_future_and_replay(self):
        p=dict(max_odom_age=.2,max_sonar_age=.3,max_cross_source_skew=.2)
        a,b=Monitor(p),Monitor(p)
        for now,inputs in [(1.,[dict(source='sonar',stamp=2.,errors=[])]),(2.,[]),(.1,[])]:
            self.assertEqual(a.step(now,inputs),b.step(now,inputs))

if __name__=='__main__':unittest.main()
