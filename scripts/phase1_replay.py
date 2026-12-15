#!/usr/bin/env python3
"""Replay v3 arrivals or benchmark a synthetic wall, without ROS."""
import argparse
import base64
import hashlib
import json
from collections import defaultdict
from time import perf_counter

import numpy as np
import yaml

from uoa_core.evidence_map import EvidenceMap
from uoa_core.guidance import guide
from uoa_core.local_channel import build_channels
from uoa_core.rolling_trajectory import RolloutModel, choose_trajectory
from uoa_core.semantic_mapping import Calibration, Grid, convert_frame
from uoa_core.recording import json_restore, json_safe
from uoa_core.runtime import Monitor, PROFILE


def synthetic(count):
    angles = np.linspace(-.65, .65, 512)
    ranges = np.arange(1, 400) * .05
    bins = np.searchsorted(ranges, 10 / np.cos(angles))
    image = np.zeros((399, 512), dtype=np.uint8)
    for offset in range(3):
        image[bins + offset, np.arange(512)] = 200
    sonar = dict(profile=PROFILE, beams=512, ranges=ranges.tolist(),
                 directions=np.stack((np.cos(angles), np.sin(angles), angles*0), axis=1).tolist(),
                 intensity_u8_base64=base64.b64encode(image).decode())
    for i in range(count):
        stamp = 1 + i*.25
        pose = dict(position=[0., 0., 0.], quaternion=[0., 0., 0., 1.],
                    frame='blueview_p900_link', stamp=stamp)
        entry = dict(source='sonar', errors=[], stamp=stamp, sensor_pose=pose, sonar=sonar,
                     frame='blueview_p900_forward_sonar_optical_link')
        yield 0, stamp, [entry], [0., 0.], None, dict(pose_stamp=stamp, yaw=0., speed=0., yaw_rate=0., lateral=0.)


def recorded(path):
    with open(path, encoding='utf8') as stream:
        header = json.loads(next(stream))
        if header.get('schema') != 'uoa.phase0.record.v3':
            raise ValueError('EXPECTED_PHASE0_V3')
        monitor = Monitor(header['parameters'])
        count = 0
        for line in stream:
            row = json_restore(json.loads(line))
            if row.get('footer'):
                if (not row.get('complete') or row['records'] != count or row['dropped']
                        or stream.read().strip()):
                    raise ValueError('INCOMPLETE_RECORD')
                return
            count += 1
            now = row['time']
            report = monitor.step(now, row['arrivals'], row['clock_stalled'], row['system_events'])
            if report != row['report']:
                raise ValueError('PHASE0_REPORT_MISMATCH at decision %d' % count)
            if 'QUEUE_OVERFLOW' in report['reasons']:
                raise ValueError('QUEUE_OVERFLOW at decision %d' % count)
            reason = next((s for s in report['reasons'] if s.startswith('CLOCK_')), None)
            arrivals = [a for a in row['arrivals'] if a.get('source') == 'sonar']
            # The NPS GPU ray plugin reads the cloud in reversed column order.
            # Correct only recorded rays after verifying the unmodified v3 report.
            for entry in arrivals:
                sonar = entry.get('sonar')
                if sonar and sonar.get('profile') == PROFILE and not entry.get('errors'):
                    entry['sonar'] = dict(sonar, directions=[[x, -y, z]
                                                           for x, y, z in sonar['directions']])
            xy = motion = None
            if report['states']['odom']['state'] == 'VALID' and 'CROSS_SOURCE_SKEW' not in report['reasons']:
                odom = monitor.latest['odom']
                xy = odom['position'][:2]
                if all(k in odom for k in ('quaternion','world_angular','horizontal_forward',
                                           'horizontal_lateral','yaw')):
                    qx,qy,qz,qw = odom['quaternion']
                    fx,fy,fz = 1-2*(qy*qy+qz*qz),2*(qx*qy+qw*qz),2*(qx*qz-qw*qy)
                    wx,wy,wz = odom['world_angular']
                    planar = fx*fx+fy*fy
                    if planar > 1e-8:
                        motion = dict(pose_stamp=odom['stamp'],yaw=odom['yaw'],
                                      speed=odom['horizontal_forward'],lateral=odom['horizontal_lateral'],
                                      yaw_rate=wz-fz*(wx*fx+wy*fy)/planar)
            yield monitor.epoch, now, arrivals, xy, reason, motion
        raise ValueError('MISSING_FOOTER')


def run(rows, config, output):
    grid = Grid(**config['grid'])
    cal = Calibration(**config['calibration'])
    interval = config['ping_interval']
    verified = {tuple(pair) for pair in config.get('verified_pings', [])}
    rollout = RolloutModel(**config['rollout']) if 'rollout' in config else None
    previous_epoch = None
    previous_guidance = None
    guidance_context = config.get('guidance_context', 'offline')
    timings = defaultdict(list)
    digest = hashlib.sha256()
    decisions = accepted = 0
    with open(output, 'x', encoding='utf8') as stream:
        stream.write(json.dumps(dict(schema='uoa.phase1.offline.v1', config=config))+'\n')
        for epoch, now, arrivals, xy, clock_error, motion in rows:
            start = perf_counter()
            if epoch != previous_epoch:
                core = EvidenceMap(grid, interval, config['radius'])
                previous_epoch = epoch
                previous_guidance = None
                last_seen = None
            events = []
            for a in arrivals:
                stamp = a['stamp']
                event = dict(stamp=stamp)
                try:
                    if clock_error or a.get('errors'):
                        raise ValueError(clock_error or str(a['errors']))
                    if not np.isfinite(stamp) or stamp < 0 or stamp > now or now-stamp > config['max_age']:
                        raise ValueError('INVALID_OBSERVATION_TIME')
                    if last_seen is not None and stamp <= last_seen:
                        raise ValueError('DUPLICATE_OBSERVATION' if stamp == last_seen else 'LATE_OBSERVATION')
                    last_seen = stamp
                    if core.stamp is not None and stamp-core.stamp < interval:
                        raise ValueError('NONINDEPENDENT_OBSERVATION')
                    frame = convert_frame(a, grid, cal, motion_verified=(epoch, stamp) in verified)
                    for key, value in frame.timings_ms.items():
                        timings[key].append(value)
                    tick = perf_counter()
                    core.update(stamp, frame, a['sensor_pose']['position'][:2])
                    timings['update'].append(1000*(perf_counter()-tick))
                    event.update(hit=int(frame.hit.sum()), free=int(frame.free.sum()))
                    accepted += 1
                except ValueError as exc:
                    event['reason'] = str(exc)
                events.append(event)
            row = dict(epoch=epoch, time=now, events=events, clock_error=clock_error,
                       motion_allowed=False, action='NONE')
            if not clock_error:
                state = core.evaluate(now, xy)
                h = hashlib.sha256()
                for key in ('S','P','F','O','C','Q','U','last_hit','R'):
                    if state[key] is not None:
                        h.update(state[key].astype('<f8', copy=False).tobytes())
                row.update(map_digest=h.hexdigest(), source_time=core.stamp)
            if 'guidance' in config:
                if clock_error or xy is None:
                    row['guidance'] = dict(reasons=[clock_error or 'POSE_UNAVAILABLE'],
                                           branches=[], motion_allowed=False)
                    previous_guidance = None
                else:
                    tick = perf_counter()
                    row['guidance'] = guide(core, now, xy, context=[epoch, guidance_context],
                                            previous=previous_guidance, **config['guidance'])
                    previous_guidance = row['guidance']
                    timings['guidance'].append(1000*(perf_counter()-tick))
            if 'channel_length' in config:
                tick = perf_counter()
                row['channels'] = build_channels(core, now, xy, row['guidance'], config['channel_length'])
                timings['channels'].append(1000*(perf_counter()-tick))
            if rollout is not None:
                tick = perf_counter()
                if clock_error or motion is None:
                    row['rollout'] = dict(reasons=[clock_error or 'MOTION_UNAVAILABLE'],
                                          motion_allowed=False, selected=None)
                else:
                    row['rollout'] = choose_trajectory(core,now,xy,channels=row['channels'],
                                                       model=rollout,**motion)
                timings['rollout'].append(1000*(perf_counter()-tick))
            tick = perf_counter()
            line = json.dumps(json_safe(row), sort_keys=True, allow_nan=False)+'\n'
            stream.write(line)
            stream.flush()
            digest.update(line.encode())
            timings['record'].append(1000*(perf_counter()-tick))
            timings['decision'].append(1000*(perf_counter()-start))
            decisions += 1
        stream.write(json.dumps(dict(footer=True, decisions=decisions, accepted=accepted,
                                     digest=digest.hexdigest()))+'\n')
    return dict(decisions=decisions, accepted=accepted, digest=digest.hexdigest(),
                ms_p50_p95_p99={k: np.percentile(v, [50,95,99]).round(3).tolist()
                                for k,v in timings.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--synthetic', type=int, metavar='PINGS')
    source.add_argument('--record', help='phase 0 v3 JSONL')
    parser.add_argument('--config', help='calibration, grid, timing and motion evidence YAML')
    parser.add_argument('--guidance', type=float, nargs=4, metavar=('X','Y','TOL','HALF_WIDTH'),
                        help='include ranked structural paths to an ENU goal in each decision')
    parser.add_argument('--rollout-model', help='YAML file containing explicit offline motion bounds')
    parser.add_argument('--channel-length', type=float, help='evaluate this many metres of each guidance branch')
    parser.add_argument('--output', required=True, help='new output JSONL')
    args = parser.parse_args()
    if args.synthetic is not None:
        if args.synthetic <= 0 or args.config:
            parser.error('synthetic mode takes a positive ping count and built-in test configuration')
        config = dict(grid=dict(x=0., y=-8., step=.25, width=80, height=64, z_min=-.1, z_max=.1),
                      calibration=dict(min_range=.1, max_range=19., threshold=150, cluster_width=.08,
                                       range_error=.06, az_half_width=.002, el_half_width=.25,
                                       allow_free=True), radius=1., ping_interval=.25, max_age=.3,
                      verified_pings=[[0, 1+i*.25] for i in range(args.synthetic)])
        if args.guidance:
            # Include the entire starting footprint in the synthetic map.
            config['grid'].update(x=-2., width=88)
        rows = synthetic(args.synthetic)
    else:
        if not args.config:
            parser.error('--record requires --config')
        with open(args.config, encoding='utf8') as stream:
            config = yaml.safe_load(stream)
        with open(args.record, encoding='utf8') as stream:
            config['max_age'] = json.loads(next(stream))['parameters']['max_sonar_age']
        rows = recorded(args.record)
    if args.guidance:
        x, y, tolerance, width = args.guidance
        config['guidance'] = dict(goal=[x,y], tolerance=tolerance, half_width=width)
    if args.rollout_model:
        with open(args.rollout_model, encoding='utf8') as stream:
            config['rollout'] = yaml.safe_load(stream)
    if args.channel_length is not None:
        config['channel_length'] = args.channel_length
    if 'rollout' in config and 'channel_length' not in config:
        parser.error('trajectory rollouts require channel length')
    if 'channel_length' in config and 'guidance' not in config:
        parser.error('channel construction requires guidance')
    print(json.dumps(run(rows, config, args.output), indent=2))


if __name__ == '__main__':
    main()
