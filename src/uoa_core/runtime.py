"""Deterministic ENU input-boundary monitor. Never authorizes movement."""
import base64
import math
from copy import deepcopy
from dataclasses import asdict
from .config import validate_config
from .contracts import TaskGoal
from .validation import validate_task_goal
from .identity import stable_hash
from .legacy_runtime import decode_sonar as _decode_sonar

PROFILE = 'nps-ray-range-major-uint8-v1'
SCHEMA = 'uoa.phase0.monitor.v3'


def decode_sonar(beam_count, directions, ranges, data, dtype):
    result = _decode_sonar(beam_count, directions, ranges, data, dtype)
    # Lossless compact representation; avoids writing a 200k-element JSON list.
    result['intensity_u8_base64'] = base64.b64encode(bytes(result.pop('intensity_range_major'))).decode('ascii')
    return result


def finite_number(value):
    return not isinstance(value, bool) and isinstance(value, (int,float)) and math.isfinite(value)


class Monitor:
    def __init__(self, parameters):
        self.parameters = validate_config(parameters)
        self.parameter_id = stable_hash(self.parameters)
        self.sequence = 0
        self.epoch = 0
        self.last_time = None
        self.last_stamp = {}
        self.latest = {}
        self.goal = None
        self.goal_versions = {}
        self.goal_generation = 0

    def step(self, now, arrivals, clock_stalled=False, system_events=()):
        reasons, events = [], deepcopy(list(system_events))
        if not finite_number(now) or now <= 0:
            reasons.append('CLOCK_INVALID')
        if finite_number(now) and self.last_time is not None and now < self.last_time:
            self.epoch += 1
            self.latest.clear()
            self.last_stamp.clear()
            self.goal = None
            self.goal_versions.clear()
            reasons.append('CLOCK_REGRESSED')
        if finite_number(now):
            self.last_time = now
        if clock_stalled:
            reasons.append('CLOCK_STALLED')
        for entry in deepcopy(arrivals):
            source = entry.get('source')
            if source == 'goal':
                try:
                    goal = TaskGoal(**entry['goal'])
                    result = validate_task_goal(goal, self.parameters['map_frame'])
                    if not result.valid:
                        raise ValueError(','.join(result.reasons))
                    canonical = asdict(goal)
                    # Delivery time is not task identity; goals do not expire.
                    identity = {k:v for k,v in canonical.items() if k not in ('issued_time','source')}
                    fingerprint = stable_hash(identity)
                    if goal.goal_id in self.goal_versions:
                        if self.goal_versions[goal.goal_id] != fingerprint:
                            raise ValueError('GOAL_ID_REUSED')
                        if self.goal is None or self.goal['goal_id'] != goal.goal_id:
                            raise ValueError('GOAL_RETIRED')
                        continue
                    self.goal_versions[goal.goal_id] = fingerprint
                    self.goal_generation += 1
                    events.append(dict(reason='GOAL_REPLACED' if self.goal else 'GOAL_ACTIVATED',goal_id=goal.goal_id))
                    self.goal = canonical
                except (KeyError,TypeError,ValueError,OverflowError) as exc:
                    events.append(dict(reason='GOAL_REJECTED',details=str(exc)))
                continue
            if source == 'cancel':
                if self.goal and entry.get('goal_id') == self.goal['goal_id']:
                    self.goal = None
                    self.goal_generation += 1
                    events.append(dict(reason='GOAL_TERMINATED'))
                else:
                    events.append(dict(reason='CANCEL_ID_MISMATCH'))
                continue
            stamp = entry.get('stamp')
            reason = None
            if source not in ('odom','sonar'):
                reason = 'SOURCE_UNSUPPORTED'
            elif not finite_number(stamp) or stamp < 0:
                reason = 'NONFINITE_OR_INVALID_TIME'
            elif 'CLOCK_INVALID' in reasons or 'CLOCK_REGRESSED' in reasons:
                reason = 'CLOCK_INVALID'
            elif stamp > now:
                reason = 'FUTURE'
            elif source in self.last_stamp and stamp <= self.last_stamp[source]:
                reason = 'DUPLICATE' if stamp == self.last_stamp[source] else 'OUT_OF_ORDER'
            elif entry.get('errors'):
                reason = 'INPUT_INVALID'
            elif now-stamp > self.parameters['max_'+source+'_age']:
                reason = 'STALE'
            if reason:
                events.append(dict(source=source,stamp=stamp,reason=reason,details=entry.get('errors',[])))
            else:
                self.last_stamp[source] = stamp
                self.latest[source] = entry
        states = {}
        for source in ('odom','sonar'):
            entry = self.latest.get(source)
            age = now-entry['stamp'] if entry and finite_number(now) else None
            state = ('MISSING' if entry is None else 'INVALID' if age is None or age < 0
                     else 'STALE' if age > self.parameters['max_'+source+'_age'] else 'VALID')
            states[source] = dict(state=state,age=age,stamp=entry['stamp'] if entry else None)
            if state != 'VALID':
                reasons.append(source.upper()+'_'+state)
        if all(s['state']=='VALID' for s in states.values()):
            if abs(states['odom']['stamp']-states['sonar']['stamp']) > self.parameters['max_cross_source_skew']:
                reasons.append('CROSS_SOURCE_SKEW')
        for event in system_events:
            if event.get('reason') in ('QUEUE_OVERFLOW','RECORDING_FAILED','RECORDING_OVERFLOW','CMD_PUBLISHER_CONFLICT'):
                reasons.append(event['reason'])
        self.sequence += 1
        map_id = stable_hash(dict(frame=self.parameters['map_frame'],space=self.parameters['map_space_id'],epoch=self.epoch))
        context = stable_hash(dict(parameters=self.parameter_id,map_id=map_id,
                                   goal_id=self.goal['goal_id'] if self.goal else None,generation=self.goal_generation))
        report = dict(schema=SCHEMA,decision_id=context+':'+str(self.sequence),context_id=context,
                      map_id=map_id,parameter_id=self.parameter_id,states=states,events=events,
                      input_ready=not reasons,ready_for_snapshot=not reasons and self.goal is not None,
                      goal=self.goal,reasons=reasons+([] if self.goal else ['GOAL_NOT_CONFIGURED'])+
                      ['EVIDENCE_CALIBRATION_PENDING','PHYSICAL_UNMEASURED','PHASE0_NO_MOTION'],
                      action='NONE',motion_allowed=False)
        return deepcopy(report)
