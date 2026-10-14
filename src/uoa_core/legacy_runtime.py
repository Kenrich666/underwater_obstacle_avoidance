"""Deterministic phase-0 monitoring; never produces actuator commands."""
import math
from .identity import stable_hash

PROFILE = 'nps-ray-range-major-uint8-v1'


def decode_sonar(beam_count, directions, ranges, data, dtype):
    """Decode the audited NPS ray plugin, retaining all intensity bins.

    Only identical accumulated direction blocks are accepted. No hit/free
    threshold is inferred here. Generic ProjectedSonarImage needs another profile.
    """
    if dtype != 0 or beam_count <= 0 or not ranges:
        raise ValueError('SONAR_ENCODING_UNSUPPORTED')
    if len(data) != beam_count * len(ranges):
        raise ValueError('SONAR_DATA_SIZE')
    if len(directions) < beam_count or len(directions) % beam_count:
        raise ValueError('SONAR_DIRECTION_COUNT')
    first = directions[:beam_count]
    for i, d in enumerate(directions):
        if len(d) != 3 or not all(math.isfinite(x) for x in d):
            raise ValueError('SONAR_DIRECTION_INVALID')
        if any(abs(x-y) > 1e-6 for x,y in zip(d, first[i % beam_count])):
            raise ValueError('SONAR_DIRECTION_BLOCK_CHANGED')
    if not all(math.isfinite(x) and x >= 0 for x in ranges):
        raise ValueError('SONAR_RANGE_INVALID')
    if any(b <= a for a,b in zip(ranges, ranges[1:])):
        raise ValueError('SONAR_RANGE_ORDER')
    if any(abs(sum(x*x for x in d)-1) > 1e-4 for d in first):
        raise ValueError('SONAR_DIRECTION_NORM')
    return dict(profile=PROFILE, beams=beam_count, ranges=list(ranges),
                directions=first, intensity_range_major=list(data),
                accumulated_blocks=len(directions)//beam_count,
                evidence_ready=False, reason='EVIDENCE_CALIBRATION_PENDING')


class Monitor:
    """Replay uses saved decision times and arrivals, not replay wall speed."""
    def __init__(self, parameters):
        self.parameters = dict(parameters)
        self.parameter_id = stable_hash(parameters)
        self.sequence = 0
        self.epoch = 0
        self.last_time = None
        self.last_stamp = {}
        self.latest = {}
        self.goal = None

    def step(self, now, arrivals, clock_stalled=False):
        reasons = []
        if not math.isfinite(now) or now <= 0:
            reasons.append('CLOCK_INVALID')
        elif self.last_time is not None and now < self.last_time:
            self.epoch += 1
            self.latest.clear()
            self.last_stamp.clear()
            reasons.append('CLOCK_REGRESSED')
        if clock_stalled:
            reasons.append('CLOCK_STALLED')
        self.last_time = now
        events = []
        for entry in arrivals:
            if entry['source'] == 'goal':
                from .contracts import TaskGoal
                from .validation import validate_task_goal
                try:
                    goal = TaskGoal(**entry['goal'])
                    result = validate_task_goal(goal, 'world')
                    if not result.valid:
                        raise ValueError(','.join(result.reasons))
                    if self.goal and self.goal['goal_id'] == goal.goal_id and self.goal != entry['goal']:
                        raise ValueError('GOAL_ID_REUSED')
                    if self.goal != entry['goal']:
                        events.append(dict(reason='GOAL_REPLACED' if self.goal else 'GOAL_ACTIVATED', goal_id=goal.goal_id))
                    self.goal = entry['goal']
                except (TypeError, ValueError) as exc:
                    events.append(dict(reason='GOAL_REJECTED', details=str(exc)))
                continue
            if entry['source'] == 'cancel':
                self.goal = None
                events.append(dict(reason='GOAL_TERMINATED'))
                continue
            source, stamp = entry['source'], entry['stamp']
            reason = None
            if source not in ('odom', 'sonar'):
                reason = 'SOURCE_UNSUPPORTED'
            elif not math.isfinite(stamp):
                reason = 'NONFINITE_TIME'
            elif stamp > now:
                reason = 'FUTURE'
            elif source in self.last_stamp and stamp <= self.last_stamp[source]:
                reason = 'DUPLICATE' if stamp == self.last_stamp[source] else 'OUT_OF_ORDER'
            elif entry.get('errors'):
                reason = 'INPUT_INVALID'
            if reason:
                events.append(dict(source=source, stamp=stamp, reason=reason,
                                   details=entry.get('errors', [])))
            else:
                self.last_stamp[source] = stamp
                self.latest[source] = entry
        states = {}
        for source in ('odom', 'sonar'):
            entry = self.latest.get(source)
            age = now-entry['stamp'] if entry else None
            state = 'MISSING' if entry is None else ('STALE' if age > self.parameters['max_'+source+'_age'] else 'VALID')
            states[source] = dict(state=state, age=age, stamp=entry['stamp'] if entry else None)
            if state != 'VALID':
                reasons.append(source.upper()+'_'+state)
        if all(x['state']=='VALID' for x in states.values()):
            if abs(states['odom']['stamp']-states['sonar']['stamp']) > self.parameters['max_cross_source_skew']:
                reasons.append('CROSS_SOURCE_SKEW')
        self.sequence += 1
        context = stable_hash(dict(parameters=self.parameter_id, epoch=self.epoch, goal=self.goal))
        return dict(schema='uoa.phase0.monitor.v2', decision_id=context+':'+str(self.sequence),
                    context_id=context, parameter_id=self.parameter_id, states=states,
                    events=events, input_ready=not reasons,
                    goal=self.goal, reasons=reasons+([] if self.goal else ['GOAL_NOT_CONFIGURED'])+['EVIDENCE_CALIBRATION_PENDING','PHASE0_NO_MOTION'],
                    action='NONE', motion_allowed=False)
