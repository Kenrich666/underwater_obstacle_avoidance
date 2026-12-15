"""Phase 0 fault/recovery acceptance, independent of Gazebo."""
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace as N
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from uoa_core.config import validate_config
from uoa_core.runtime import Monitor
from uoa_core.adapters import state_from_message
from uoa_core.recording import Recorder,InputQueue,json_restore,json_safe
from uoa_core.identity import stable_hash


def goal(identity='g1', **kwargs):
    result=dict(goal_id=identity,frame_id='world',center_xy=[1.,2.],r_success=.5,r_arrival=1.,
                require_heading=True,heading=1.,heading_tolerance=.1)
    result.update(kwargs)
    return dict(source='goal',goal=result)


class AcceptanceTests(unittest.TestCase):
    def test_configuration_rejects_invalid_and_ned(self):
        for values in [dict(max_sonar_age=float('nan')),dict(max_odom_age=-1),dict(queue_capacity=True),
                       dict(map_frame='world_ned'),dict(motion_allowed=True),dict(unknown=1)]:
            with self.assertRaises(ValueError):validate_config(values)
        self.assertEqual(stable_hash(validate_config(dict(max_odom_age=1))),
                         stable_hash(validate_config(dict(max_odom_age=1.))))

    def test_goal_heading_duplicate_reuse_cancel_and_retirement(self):
        m=Monitor({})
        a=m.step(1,[goal()]);self.assertEqual(a['events'][0]['reason'],'GOAL_ACTIVATED')
        self.assertEqual(m.step(2,[goal(issued_time=999)])['events'],[])
        r=m.step(3,[goal(heading=2)])
        self.assertEqual(r['events'][0]['reason'],'GOAL_REJECTED')
        self.assertEqual(r['goal']['heading'],1.)
        self.assertEqual(m.step(4,[dict(source='cancel',goal_id='wrong')])['goal']['goal_id'],'g1')
        m.step(5,[dict(source='cancel',goal_id='g1')])
        self.assertIsNone(m.step(6,[goal()])['goal'])
        self.assertEqual(m.step(7,[goal('g2')])['goal']['goal_id'],'g2')

    def test_invalid_goal_preserves_previous(self):
        m=Monitor({});m.step(1,[goal()])
        for bad in [goal('bad',heading_tolerance=0),goal('bad',center_xy=[float('inf'),0]),
                    goal('bad',frame_id='world_ned'),goal('bad',center_xy=[])]:
            r=m.step(2,[bad]);self.assertEqual(r['goal']['goal_id'],'g1')
            self.assertEqual(r['events'][0]['reason'],'GOAL_REJECTED')

    def test_missing_stale_recovery_and_invalid_clock(self):
        m=Monitor({});self.assertFalse(m.step(1,[])['input_ready'])
        data=lambda t:[dict(source=s,stamp=t,errors=[]) for s in ('odom','sonar')]
        self.assertTrue(m.step(2,data(2))['input_ready'])
        self.assertFalse(m.step(3,[])['input_ready'])
        self.assertTrue(m.step(4,data(4))['input_ready'])
        self.assertFalse(m.step(4,[],True)['input_ready'])
        self.assertFalse(m.step(float('nan'),[])['input_ready'])
        m.step(.1,[]);self.assertEqual(m.latest,{})
        self.assertFalse(m.step(0,[])['input_ready'])

    def test_future_and_tf_errors_do_not_establish_valid_input(self):
        m=Monitor({})
        r=m.step(1,[dict(source='sonar',stamp=1.00001,errors=[]),
                    dict(source='odom',stamp=1,errors=['TF_UNAVAILABLE'])])
        self.assertEqual([e['reason'] for e in r['events']],['FUTURE','INPUT_INVALID'])
        self.assertFalse(r['input_ready'])

    def test_world_velocity_rotates_to_body(self):
        msg=N(header=N(frame_id='world'),child_frame_id='rexrov2/base_link',
              pose=N(pose=N(position=N(x=0,y=0,z=-76),
                            orientation=N(x=0,y=0,z=math.sqrt(.5),w=math.sqrt(.5)))),
              twist=N(twist=N(linear=N(x=0,y=2,z=0),angular=N(x=0,y=0,z=.1))))
        state=state_from_message(msg,validate_config({}))
        self.assertAlmostEqual(state['body_linear'][0],2.)
        self.assertAlmostEqual(state['horizontal_lateral'],0.)

    def test_input_queue_bound_and_recovery(self):
        q=InputQueue(1);self.assertTrue(q.put(1));self.assertFalse(q.put(2))
        self.assertEqual(q.drain(),([1],1));self.assertTrue(q.put(3))
        self.assertEqual(q.drain(),([3],0))

    def test_recording_open_and_write_failure(self):
        def fail(*args,**kwargs):raise OSError('disk unavailable')
        r=Recorder('unused',{},2,opener=fail)
        self.assertIsNotNone(r.error);self.assertFalse(r.submit({}));r.close()
        class Broken(io.StringIO):
            def write(self,data):
                if self.tell():raise OSError('disk full')
                return super().write(data)
        r=Recorder('unused',{},2,opener=lambda *a,**k:Broken())
        r.submit(dict(a=1));r.close();self.assertIn('disk full',r.error)

    def test_writer_queue_saturation_is_visible(self):
        entered=threading.Event();release=threading.Event()
        class Slow(io.StringIO):
            def write(self,data):
                if self.tell() and not entered.is_set():
                    entered.set();release.wait(2)
                return super().write(data)
        r=Recorder('unused',{},1,opener=lambda *a,**k:Slow())
        self.assertTrue(r.submit(dict(x=1)));self.assertTrue(entered.wait(1))
        self.assertTrue(r.submit(dict(x=2)));self.assertFalse(r.submit(dict(x=3)))
        self.assertEqual(r.dropped,1);release.set();r.close()

    def test_complete_replay_and_truncation(self):
        root=Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'record.jsonl';m=Monitor({})
            r=Recorder(str(path),dict(schema='uoa.phase0.record.v3',parameters=m.parameters),16)
            for now,arrivals in [(1,[goal()]),(2,[dict(source='cancel',goal_id='g1')]),(.1,[])]:
                r.submit(dict(time=now,arrivals=arrivals,clock_stalled=False,system_events=[],
                              report=m.step(now,arrivals)))
            r.close();self.assertIsNone(r.error)
            command=[sys.executable,str(root/'scripts/phase0_replay.py'),str(path)]
            env=dict(os.environ,PYTHONPATH=str(root/'src'))
            self.assertEqual(subprocess.run(command,env=env,capture_output=True).returncode,0)
            lines=path.read_text().splitlines();path.write_text('\n'.join(lines[:-1])+'\n')
            self.assertNotEqual(subprocess.run(command,env=env,capture_output=True).returncode,0)

    def test_report_does_not_alias_mutable_goal(self):
        m=Monitor({});entry=goal();r=m.step(1,[entry])
        entry['goal']['center_xy'][0]=999;r['goal']['center_xy'][0]=888
        self.assertEqual(m.step(2,[])['goal']['center_xy'],[1.,2.])

    def test_nonfinite_recording_roundtrip(self):
        value=json_restore(json.loads(json.dumps(json_safe(dict(x=float('nan'))),allow_nan=False)))
        self.assertTrue(math.isnan(value['x']))

if __name__=='__main__':unittest.main()
