#!/usr/bin/env python3
"""Bounded, read-only ENU monitoring. Publishes diagnostics and reports only."""
import argparse
import json
import math
import time
from pathlib import Path
import yaml
import rosgraph
import rospy
import tf2_ros
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from marine_acoustic_msgs.msg import ProjectedSonarImage
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Header
from underwater_obstacle_avoidance.msg import Phase0Goal
from uoa_core.config import validate_config
from uoa_core.adapters import state_from_message,sonar_from_message,goal_from_message
from uoa_core.runtime import Monitor
from uoa_core.recording import InputQueue,Recorder,json_safe


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration',type=float,default=60)
    parser.add_argument('--output',default='/tmp/uoa_phase0')
    parser.add_argument('--config',help='YAML path; otherwise use private ~config')
    args,_=parser.parse_known_args()
    if not math.isfinite(args.duration) or args.duration<0:
        parser.error('duration must be finite and nonnegative')
    rospy.init_node('phase0_input_monitor',disable_signals=True)
    if args.config:
        with open(args.config) as stream:
            config=yaml.safe_load(stream)
    else:
        config=rospy.get_param('~config',{})
    parameters=validate_config(config)
    core=Monitor(parameters)
    directory=Path(args.output)/('run-'+str(time.time_ns()))
    try:
        directory.mkdir(parents=True)
    except OSError as exc:
        rospy.logerr('Recording directory unavailable: %s',exc)
    recorder=Recorder(str(directory/'decisions.jsonl'),
                      dict(schema='uoa.phase0.record.v3',parameters=parameters),parameters['writer_capacity'])
    inputs=InputQueue(parameters['queue_capacity'])
    buffer=tf2_ros.Buffer(rospy.Duration(30))
    listener=tf2_ros.TransformListener(buffer)
    diagnostics=rospy.Publisher('~diagnostics',DiagnosticArray,queue_size=2)
    reports=rospy.Publisher('~report',String,queue_size=2)

    def callback(source):
        def receive(msg):
            # No disk I/O, TF waits or matrix conversion in subscription callbacks.
            inputs.put((source,msg,rospy.Time.now().to_sec()))
        return receive

    subscriptions=[
        rospy.Subscriber('~goal',Phase0Goal,callback('goal'),queue_size=10),
        rospy.Subscriber('~cancel',String,callback('cancel'),queue_size=10),
        rospy.Subscriber(parameters['odom_topic'],Odometry,callback('odom'),queue_size=10),
        rospy.Subscriber(parameters['sonar_topic'],ProjectedSonarImage,callback('sonar'),queue_size=2)]
    start=time.monotonic()
    last_clock=None
    last_advance=start
    graph_due=start
    graph_events=[]
    try:
        while not rospy.is_shutdown() and (args.duration==0 or time.monotonic()-start<args.duration):
            time.sleep(parameters['decision_period'])
            batch,dropped=inputs.drain()
            arrivals=[]
            for source,msg,received in batch:
                if source=='cancel':
                    arrivals.append(dict(source=source,goal_id=msg.data,received=received))
                    continue
                if source=='goal':
                    arrivals.append(dict(source=source,goal=goal_from_message(msg),received=received))
                    continue
                row=dict(source=source,stamp=msg.header.stamp.to_sec(),received=received,
                         frame=msg.header.frame_id,errors=[])
                try:
                    if source=='odom':
                        row.update(state_from_message(msg,parameters))
                    else:
                        row['sonar']=sonar_from_message(msg,parameters)
                        # Audited ray plugin publishes sensor XYZ despite optical header.
                        transform=buffer.lookup_transform(parameters['map_frame'],parameters['sensor_frame'],
                                                          msg.header.stamp,rospy.Duration(0))
                        p,q=transform.transform.translation,transform.transform.rotation
                        row['sensor_pose']=dict(position=[p.x,p.y,p.z],quaternion=[q.x,q.y,q.z,q.w],
                                                frame=parameters['sensor_frame'],stamp=transform.header.stamp.to_sec())
                except tf2_ros.TransformException as exc:
                    row['errors'].append('TF_UNAVAILABLE')
                    row['tf_error']=str(exc)
                except (ValueError,TypeError,OverflowError) as exc:
                    row['errors'].append(str(exc))
                arrivals.append(row)
            # Evaluate ages after normalization work; do not hide processing latency.
            now=rospy.Time.now().to_sec()
            if now!=last_clock:
                if last_clock is not None and now<last_clock:
                    buffer.clear()
                last_clock,last_advance=now,time.monotonic()
            stalled=time.monotonic()-last_advance>parameters['clock_stall_wall']
            if time.monotonic()>=graph_due:
                graph_due=time.monotonic()+5
                try:
                    graph=rosgraph.Master(rospy.get_name()).getSystemState()
                    publishers=dict(graph[0]).get(parameters['cmd_topic'],[])
                    graph_events=[dict(reason='CMD_PUBLISHERS',nodes=publishers)]
                    if len(publishers)>1:
                        graph_events.append(dict(reason='CMD_PUBLISHER_CONFLICT',nodes=publishers))
                except Exception as exc:
                    graph_events=[dict(reason='ROS_GRAPH_UNAVAILABLE',details=str(exc))]
            system_events=list(graph_events)
            if dropped:
                system_events.append(dict(reason='QUEUE_OVERFLOW',count=dropped))
            if recorder.error:
                system_events.append(dict(reason='RECORDING_FAILED',details=recorder.error))
            if recorder.dropped:
                system_events.append(dict(reason='RECORDING_OVERFLOW',count=recorder.dropped))
            report=core.step(now,arrivals,stalled,system_events)
            recorder.submit(dict(time=now,arrivals=arrivals,clock_stalled=stalled,
                                 system_events=system_events,report=report))
            reports.publish(String(json.dumps(json_safe(report),allow_nan=False)))
            status=DiagnosticStatus(level=DiagnosticStatus.WARN,name='phase0/input_monitor',
                                    message=';'.join(report['reasons']),hardware_id='rexrov2')
            status.values=[KeyValue('decision_id',report['decision_id']),KeyValue('motion_allowed','false'),
                           KeyValue('ready_for_snapshot',str(report['ready_for_snapshot'])),
                           KeyValue('states',json.dumps(report['states']))]
            if recorder.error:
                status.level=DiagnosticStatus.ERROR
                status.values.append(KeyValue('recording_error',recorder.error))
            diagnostics.publish(DiagnosticArray(header=Header(stamp=rospy.Time.now()),status=[status]))
    except KeyboardInterrupt:
        pass
    finally:
        for subscription in subscriptions:
            subscription.unregister()
        recorder.close()
        if recorder.error or recorder.dropped:
            rospy.logerr('Incomplete recording: error=%s dropped=%s',recorder.error,recorder.dropped)
        rospy.signal_shutdown('phase0 completed')
        print(str(directory))


if __name__=='__main__':
    main()
