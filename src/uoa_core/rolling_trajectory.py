"""Offline rollouts of bounded unicycle controls, with delayed braking checks."""
import math
from dataclasses import asdict, dataclass

import numpy as np

from .shared_safety import immediate_hazard


@dataclass(frozen=True)
class RolloutModel:
    speed: float
    yaw_rate: float
    accel: float
    angular_accel: float
    brake: float
    latency: float
    lateral_accel: float
    horizon: float
    first_segment: float
    step: float
    position_error: float = 0.

    def __post_init__(self):
        if (not all(math.isfinite(v) for v in vars(self).values())
                or min(self.speed, self.yaw_rate, self.accel, self.angular_accel, self.brake,
                       self.latency, self.lateral_accel, self.horizon, self.first_segment, self.step) <= 0
                or not self.step <= self.first_segment <= self.horizon or self.position_error < 0):
            raise ValueError('INVALID_ROLLOUT_MODEL')


def _advance(state, target, dt, model, braking=False):
    x,y,yaw,v,w,error = state
    av = model.brake if braking or target[0]<v else model.accel
    v1 = v + max(-av*dt, min(av*dt,target[0]-v))
    w1 = w + max(-model.angular_accel*dt,min(model.angular_accel*dt,target[1]-w))
    # Integrate the saturated scalar ramps exactly, including target arrival
    # inside a step. Only the planar position quadrature needs an error bound.
    length = v1*dt + (v-v1)*abs(v1-v)/(2*av)
    angle = w1*dt + (w-w1)*abs(w1-w)/(2*model.angular_accel)
    direction = yaw+angle/2
    error += length*max(abs(w),abs(w1))*dt
    return (x+length*math.cos(direction), y+length*math.sin(direction),
            yaw+angle,v1,w1,error)


class _Checker:
    def __init__(self, mapping, layers, now, model):
        self.grid = mapping.grid
        self.radius = mapping.radius
        self.model = model
        self.witness = None
        self.obstacle = layers['P'] >= .7
        self.risk = immediate_hazard(mapping, now, layers)
        with np.errstate(divide='ignore'):
            self.tf = mapping.observation_lifetime*np.log(layers['F']/.5)
            self.to = mapping.observation_lifetime*np.log(layers['O']/.25)

    def note_margin(self, margin, t, state):
        if self.witness is None or margin < self.witness['metres']:
            self.witness = dict(metres=float(margin), checked_at=t, xy=list(state[:2]))

    def interval(self, state, after, dt, latest, tube, chain, index):
        x,y = state[:2]
        distance = max(state[3],after[3])*dt
        bound = tube + self.model.position_error + state[5] + distance
        radius = self.radius+bound
        g = self.grid
        boundary = min(x-g.x, y-g.y, g.x+g.width*g.step-x, g.y+g.height*g.step-y)
        margin = min(g.step,boundary-radius)
        # Include one extra grid step. Cells outside the local box have
        # clearance of at least that much, even after allowing for the tube.
        window = radius+g.step
        c0 = max(0,math.ceil((x-window-g.x)/g.step)-1)
        c1 = min(g.width,math.floor((x+window-g.x)/g.step)+1)
        r0 = max(0,math.ceil((y-window-g.y)/g.step)-1)
        r1 = min(g.height,math.floor((y+window-g.y)/g.step)+1)
        if boundary <= radius:
            self.note_margin(margin, latest, state)
            return 'MAP_BOUNDARY', None, index
        xs = g.x+np.arange(c0,c1)*g.step
        ys = g.y+np.arange(r0,r1)[:,None]*g.step
        dx = np.maximum(0.,np.maximum(xs-x,x-xs-g.step))
        dy = np.maximum(0.,np.maximum(ys-y,y-ys-g.step))
        squared = dx*dx+dy*dy
        region = np.s_[r0:r1,c0:c1]
        for reason, invalid in (('PERSISTENT_OBSTACLE',self.obstacle[region]),
                                ('IMMEDIATE_RISK',self.risk[region]),
                                ('FREE_EXPIRED',self.tf[region]<latest),
                                ('OBSERVATION_EXPIRED',self.to[region]<=latest)):
            if invalid.any():
                nearest = np.argmin(np.where(invalid,squared,np.inf))
                row,col = np.unravel_index(nearest,invalid.shape)
                slack = math.sqrt(squared[row,col])-radius
                margin = min(slack,margin)
                if slack <= 0:
                    cell = [int(row)+r0,int(col)+c0]
                    if reason == 'FREE_EXPIRED' and self.tf[tuple(cell)] < 0:
                        reason = 'FREE_UNCONFIRMED'
                    if reason == 'OBSERVATION_EXPIRED' and self.to[tuple(cell)] <= 0:
                        reason = 'OBSERVATION_UNKNOWN'
                    self.note_margin(margin,latest,state)
                    return reason,cell,index
        self.note_margin(margin,latest,state)
        if chain is not None:
            centers,radii = chain
            margins = radii - np.hypot(centers[:,0]-x,centers[:,1]-y)
            # Transfer at a common point through consecutive disks. Never
            # jump ahead at a spatial crossing of a folded path.
            valid = np.flatnonzero(margins[index:] < bound-distance)
            end = index+int(valid[0]) if valid.size else len(radii)
            choices = np.flatnonzero(margins[index:end] >= bound)
            if not choices.size:
                return 'CHANNEL_CONTAINMENT', None, index
            # Choose the greatest overlap slack. The farthest admissible disk
            # can lose overlap immediately when a stop envelope grows.
            index += int(choices[np.argmax(margins[index+choices])])
        return None,None,index


def _rollout(check, initial, target, horizon, chain):
    model = check.model
    state = initial
    time = 0.
    index = 0
    trace = [list(initial[:5])]
    suffixes = 0
    check.witness = None
    def failure(code, cell, t, s, trigger, pad):
        return dict(passed=False, reason=code, cell=cell, checked_at=t, xy=list(s[:2]),
                    brake_start_interval=trigger, interval_padding=pad, trajectory=trace,
                    swept_margin_lower_bound=check.witness)
    # For a brake trigger inside a primary time step, brake starts from a
    # nearby state on the same nominal delayed path. Bound translation and
    # velocity/yaw differences over the whole braking interval with the unicycle
    # position and angle rate bounds. Independent monotone braking does not amplify |dv|,|dw|.
    while True:
        dt = min(model.step,max(0.,horizon-time))
        trigger = [time,time+dt]
        delayed = state
        stop_trace = [list(state[:5])]
        t = time
        k = index
        for period, braking in ((model.latency,False), (None,True)):
            duration = period
            if braking:
                vbound = min(model.speed,delayed[3]+model.accel*dt)
                wbound = min(model.yaw_rate,abs(delayed[4])+model.angular_accel*dt)
                duration = math.ceil(max(vbound/model.brake,wbound/model.angular_accel)/model.step)*model.step
            elapsed = 0.
            while elapsed < duration-1e-12:
                step = min(model.step,duration-elapsed)
                nxt = _advance(delayed,(0.,0.) if braking else target,step,model,braking)
                shift = model.speed*dt
                if braking:
                    tau = elapsed+step
                    shift += dt*(max(model.accel,model.brake)*tau +
                                 model.speed*(model.yaw_rate*tau+model.angular_accel*tau*tau/2))
                reason,cell,k = check.interval(delayed,nxt,step,t+step+dt,shift,chain,k)
                if reason:
                    return failure(reason,cell,t+step+dt,delayed,trigger,shift)
                vmax = min(model.speed,max(delayed[3],nxt[3])+max(model.accel,model.brake)*dt)
                wmax = min(model.yaw_rate,max(abs(delayed[4]),abs(nxt[4]))+model.angular_accel*dt)
                if vmax*wmax > model.lateral_accel:
                    return failure('LATERAL_ACCEL',None,t,delayed,trigger,shift)
                delayed,t,elapsed = nxt,t+step,elapsed+step
                if dt <= 1e-12:
                    stop_trace.append(list(nxt[:5]))
        suffixes += 1
        if dt <= 1e-12:
            break
        nxt = _advance(state,target,dt,model)
        if max(state[3],nxt[3])*max(abs(state[4]),abs(nxt[4])) > model.lateral_accel:
            return failure('LATERAL_ACCEL',None,time,state,None,0.)
        reason,cell,index = check.interval(state,nxt,dt,time+dt,0.,chain,index)
        if reason:
            return failure(reason,cell,time+dt,state,None,0.)
        state,time = nxt,time+dt
        trace.append(list(state[:5]))
    return dict(passed=True, trajectory=trace, stop_end=list(delayed[:5]),
                stop_time=t, suffix_intervals=suffixes, swept_margin_lower_bound=check.witness,
                final_stop_suffix=stop_trace)


def choose_trajectory(mapping, now, xy, pose_stamp, yaw, speed, yaw_rate, channels, model, lateral=0.):
    """Evaluate finite controls offline. Reports contain no ROS commands."""
    initial = dict(xy=xy, yaw=yaw, speed=speed, yaw_rate=yaw_rate, lateral=lateral,
                   pose_stamp=pose_stamp)
    report = dict(schema='uoa.phase4.rollout.v1', context_id=channels.get('context_id'),
                  time=now, initial=initial, model=asdict(model), motion_allowed=False,
                  selected=None, attempts=[], reasons=[])
    if channels.get('reasons') and channels['reasons'] != ['START_IN_GOAL_SET']:
        report['reasons'].extend(channels['reasons'])
    if (pose_stamp is None or xy is None or mapping.stamp is None or
            not all(math.isfinite(v) for v in (now,pose_stamp,*xy,yaw,speed,yaw_rate,lateral)) or
            not 0<=now-pose_stamp<=.2 or not 0<=now-mapping.stamp<=.3 or
            abs(mapping.stamp-pose_stamp)>.2 or not 0<=speed<=model.speed or
            abs(yaw_rate)>model.yaw_rate or channels['time']!=now or
            channels['source_time']!=mapping.stamp or tuple(channels['start'] or ())!=tuple(xy)):
        report['reasons'].append('PREDICTION_INPUT_INVALID')
        return report
    total_time = model.horizon+model.latency+max(model.speed/model.brake,model.yaw_rate/model.angular_accel)
    if abs(lateral)*total_time > model.position_error:
        report['reasons'].append('LATERAL_DRIFT_OUT_OF_BOUNDS')
        return report
    start = (*xy,yaw,speed,yaw_rate,0.)
    check = _Checker(mapping,mapping.evaluate(now,xy),now,model)
    report['fallback'] = _rollout(check,start,(speed,yaw_rate),0.,None)
    choices = []
    for rank,channel in enumerate(channels['channels']):
        if not channel['connected_prefix']:
            continue
        disks = channel['disks']
        centers = np.asarray([d['xy'] for d in disks])
        chain = centers,np.array([d['radius'] for d in disks])
        for horizon in dict.fromkeys((model.horizon,max(model.first_segment,model.horizon/2))):
            accepted = False
            for v in (model.speed, model.speed/2):
                for w in (-model.yaw_rate,0.,model.yaw_rate):
                    result = _rollout(check,start,(v,w),horizon,chain)
                    result.update(branch_id=channel['branch_id'], target=[v,w], horizon=horizon)
                    report['attempts'].append(result)
                    if result['passed']:
                        end = result['trajectory'][-1]
                        idx = int(np.argmin(np.linalg.norm(centers-end[:2],axis=1)))
                        progress = disks[idx]['s']
                        result['channel_progress'] = progress
                        if progress > 0:
                            choices.append((rank,-progress,abs(w),len(report['attempts'])-1))
                            accepted = True
            if accepted:
                break
    if choices:
        report['selected'] = min(choices)[-1]
    else:
        report['reasons'].append('NO_EXECUTABLE_PREFIX')
    return report
