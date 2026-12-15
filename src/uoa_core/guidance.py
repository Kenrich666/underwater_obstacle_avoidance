"""Finite, target-aligned structural guidance. All geometry is in ENU metres."""
import heapq
import math
from collections import Counter
from dataclasses import asdict

import numpy as np

from .identity import stable_hash
from .swept_grid import disk_contacts


class _Space:
    def __init__(self, grid, radius, occupied, unknown):
        self.grid, self.radius, self.unknown = grid, radius, unknown
        rows, cols = np.nonzero(occupied)
        self.xs = grid.x + cols*grid.step
        self.ys = grid.y + rows*grid.step

    def boundary(self, p):
        g = self.grid
        return min(p[0]-g.x, g.x+g.width*g.step-p[0],
                   p[1]-g.y, g.y+g.height*g.step-p[1])

    def clearance(self, p):
        if not len(self.xs):
            return math.inf
        h = self.grid.step
        dx = np.maximum(0., np.maximum(self.xs-p[0], p[0]-self.xs-h))
        dy = np.maximum(0., np.maximum(self.ys-p[1], p[1]-self.ys-h))
        return float(np.hypot(dx, dy).min()) - self.radius

    def allowed(self, p):
        return self.boundary(p) > self.radius and self.clearance(p) > 0

    def edge(self, a, b):
        """Endpoints are qualified. The rectangular map's eroded domain is convex."""
        length = math.dist(a, b)
        mid = ((a[0]+b[0])/2, (a[1]+b[1])/2)
        margin = self.clearance(mid)
        if margin <= length/2 and length:
            direction = ((b[0]-a[0])/length, (b[1]-a[1])/length)
            lo, hi = disk_contacts(a, direction, self.radius, self.xs, self.ys, self.grid.step)
            if np.any((hi >= lo) & (lo <= length)):
                return None
        g = self.grid
        col = math.floor((mid[0]-g.x)/g.step)
        row = math.floor((mid[1]-g.y)/g.step)
        unknown = float(self.unknown[row,col])
        penalty = math.exp(-max(0.,margin)/(self.radius/2))
        return length*(1+2*unknown+penalty), length, unknown, penalty


def _shortest(graph, root):
    # Full coordinate sequence provides a deterministic final tie break.
    heap = [(0., 0., (root,))]
    best = {root: heap[0]}
    while heap:
        item = heapq.heappop(heap)
        cost, length, path = item
        node = path[-1]
        if best[node] != item:
            continue
        for other, edge in graph[node].items():
            candidate = (cost+edge[0], length+edge[1], path+(other,))
            if other not in best or candidate < best[other]:
                best[other] = candidate
                heapq.heappush(heap, candidate)
    return best


def _erase_loops(path):
    result, positions = [], {}
    for node in path:
        if node in positions:
            while result[-1] != node:
                del positions[result.pop()]
        else:
            positions[node] = len(result)
            result.append(node)
    return tuple(result)


def _terminals(space, graph, nodes, goal, tolerance, xy, cs, sn, half_width, start_tree, bound, world, report):
    h = space.grid.step
    samples = {goal}
    diag = math.sqrt(2)*h
    for p in graph:
        delta = math.dist(p,goal)
        if delta <= tolerance:
            samples.add(p)
        elif delta <= tolerance+diag:
            samples.add(tuple(v+(q-v)*tolerance/delta for v,q in zip(goal,p)))
    if not space.allowed(goal):
        report['reasons'].append('GOAL_CENTER_BLOCKED')
    terminals = {}
    in_window = valid_samples = connected_samples = 0
    for p in sorted(samples):
        x,y = p[0]-xy[0],p[1]-xy[1]
        if max(abs(x*cs+y*sn),abs(y*cs-x*sn)) > half_width+1e-10:
            continue
        in_window += 1
        if not space.allowed(p):
            continue
        valid_samples += 1
        if p in graph:
            connected_samples += 1
            if p in start_tree:
                terminals[p] = {p: (0.,0.,0.,0.)}
            continue
        links = {}
        for q in graph:
            if math.dist(p,q) <= diag+1e-10:
                edge = space.edge(q,p)
                if edge is not None:
                    links[q] = edge
        connected_samples += bool(links)
        if any(q in start_tree for q in links):
            terminals[p] = links
    kind = 'GOAL_SET'
    if not terminals:
        kind = 'SEARCH_BOUNDARY'
        reason = ('GOAL_OUTSIDE_WINDOW' if not in_window else 'GOAL_SAMPLES_BLOCKED'
                  if not valid_samples else 'TERMINAL_CONNECTION_FAILED' if not connected_samples
                  else 'GOAL_UNREACHABLE_IN_GRAPH')
        report['reasons'].append(reason)
        for (i,j),p in nodes.items():
            if p == xy or p not in start_tree:
                continue
            if (max(abs(i),abs(j)) == bound or
                    any(space.boundary(world(i+di,j+dj)) <= space.radius
                        for di in (-1,0,1) for dj in (-1,0,1))):
                terminals[p] = {p:(0.,0.,0.,0.)}
    return terminals, kind


def _entrances(nodes, graph, bound, start_tree, space, report):
    reps = []
    passages = {}
    for i in range(-bound,bound+1):
        runs = []
        for j in range(-bound,bound+1):
            p = nodes.get((i,j))
            if p is None:
                continue
            if not runs or p not in graph[runs[-1][-1]]:
                runs.append([])
            runs[-1].append(p)
        for run in runs:
            middle = (np.array(run[0])+run[-1])/2
            rep = min(run,key=lambda p:(-space.clearance(p),math.dist(p,middle),p))
            clearance = space.clearance(rep)
            entry = dict(section=i, clearance=clearance if math.isfinite(clearance) else None, ends=[run[0],run[-1]], representative=rep,
                         width=math.dist(run[0],run[-1]), reachable=rep in start_tree)
            report['entrances'].append(entry)
            if len(runs)>1:
                for point in run:
                    passages[point] = len(report['entrances'])-1
            # Only split sections introduce distinct passage constraints.
            if len(runs)>1 and rep in start_tree:
                reps.append((len(report['entrances'])-1,rep))

    return reps, passages


def _candidates(reps, xy, start_tree, graph, terminals, kind, goal, tolerance, half_width, rejected, mapping):
    unique = {}
    for entrance,rep in [(None,xy)]+reps:
        tree = start_tree if rep == xy else _shortest(graph,rep)
        for end, links in terminals.items():
            choices = [(tree[q][0]+edge[0],tree[q][1]+edge[1],tree[q][2],q)
                       for q,edge in links.items() if q in tree]
            _,_,suffix,q = min(choices)
            path = _erase_loops(start_tree[rep][2][:-1]+suffix+(() if q == end else (end,)))
            if rep not in path or len(path)<2:
                rejected['FORCED_ENTRY_LOST'] += 1
                continue
            if path in unique:
                if entrance is not None:
                    unique[path]['entrances'].append(entrance)
                continue
            length = unknown = clearance = near_unknown = 0.
            near = 4*mapping.radius
            for a,b in zip(path,path[1:]):
                edge = graph[a].get(b) or links[a]
                _, ds, u, soft = edge
                if u >= .75:
                    near_unknown += max(0.,min(ds,near-length))
                length += ds
                unknown += ds*u
                clearance += ds*soft
            progress = (max(0.,math.dist(end,goal)-tolerance) -
                        max(0.,math.dist(xy,goal)-tolerance))
            terms = dict(length=length/half_width, goal=2*progress/half_width,
                         unknown=unknown/length, clearance=clearance/length)
            unique[path] = dict(path=path, endpoint=end, endpoint_kind=kind,
                                entrances=[] if entrance is None else [entrance],
                                length=length, terms=terms, score=sum(terms.values()),
                                near_unknown=near_unknown/min(length,near),
                                needs_observation=near_unknown/min(length,near) > .65)
    return unique


def guide(mapping, now, xy, goal, tolerance, half_width, context, limit=12,
          previous=None):
    """Return JSON-compatible guidance; pass the previous report for association."""
    xy, goal = tuple(xy), tuple(goal)
    if (not context or len(xy) != 2 or len(goal) != 2 or
            not all(map(math.isfinite, (*xy,*goal,now,tolerance,half_width)))
            or tolerance <= 0 or half_width < mapping.grid.step or type(limit) is not int or limit < 1):
        raise ValueError('INVALID_GUIDANCE_INPUT')
    g, h = mapping.grid, mapping.grid.step
    identity = stable_hash([context, asdict(g), mapping.radius, goal, tolerance, half_width, limit])
    report = dict(schema='uoa.phase3.guidance.v1', context_id=identity, time=now,
                  source_time=mapping.stamp, start=xy, goal=goal, tolerance=tolerance,
                  half_width=half_width, grid=asdict(g), radius=mapping.radius,
                  reasons=[], entrances=[], branches=[], motion_allowed=False)
    if mapping.stamp is None or not 0 <= now-mapping.stamp <= .3:
        report['reasons'].append('MAP_TIME_INVALID')
        return report
    state = mapping.evaluate(now)
    occupied = state['P'] >= .7
    space = _Space(g, mapping.radius, occupied, state['U'])
    report['map_digest'] = stable_hash([occupied.tolist(), state['U'].tolist()])
    if not space.allowed(xy):
        report['reasons'].append('START_FOOTPRINT_BLOCKED')
        return report
    if math.dist(xy,goal) <= tolerance:
        report['reasons'].append('START_IN_GOAL_SET')
        return report
    angle = math.atan2(goal[1]-xy[1], goal[0]-xy[0])
    cs, sn = math.cos(angle), math.sin(angle)
    def world(i,j):
        return (xy[0]+h*(i*cs-j*sn), xy[1]+h*(i*sn+j*cs))

    nodes, graph = {}, {}
    bound = math.floor(half_width/h)
    for i in range(-bound,bound+1):
        for j in range(-bound,bound+1):
            p = world(i,j)
            if space.allowed(p):
                nodes[i,j] = p
                graph[p] = {}
    rejected = Counter()
    report['first_rejected_edge'] = None
    for (i,j), p in nodes.items():
        for di,dj in ((0,1),(1,-1),(1,0),(1,1)):
            q = nodes.get((i+di,j+dj))
            if q is None:
                continue
            edge = space.edge(p,q)
            if edge is None:
                rejected['EDGE_SWEEP_BLOCKED'] += 1
                if report['first_rejected_edge'] is None:
                    report['first_rejected_edge'] = [p,q]
            else:
                graph[p][q] = graph[q][p] = edge
    start_tree = _shortest(graph, xy)
    reps, passages = _entrances(nodes, graph, bound, start_tree, space, report)
    terminals, kind = _terminals(space, graph, nodes, goal, tolerance, xy, cs, sn, half_width, start_tree, bound, world, report)
    unique = _candidates(reps, xy, start_tree, graph, terminals, kind, goal, tolerance, half_width, rejected, mapping)
    ordered = sorted(unique.values(),key=lambda b:(b['score'],b['length'],b['endpoint'],b['path']))
    report.update(nodes=len(nodes), reachable=len(start_tree), terminal_samples=len(terminals),
                  generated=len(unique), pruned=max(0,len(unique)-limit), rejected=dict(rejected))
    # Different endpoints in the goal disk can consume all slots on one side
    # of a wall. Reserve a candidate per crossed passage before filling spare slots.
    first_by_passage = {}
    for rank, branch in enumerate(ordered):
        sequence = tuple(dict.fromkeys(passages[p] for p in branch['path'] if p in passages))
        branch['passages'] = sequence
        first_by_passage.setdefault(sequence, rank)
    selected = list(first_by_passage.values())[:limit]
    if len(selected) < limit:
        selected_set = set(selected)
        selected.extend(i for i in range(len(ordered)) if i not in selected_set)
    report['branches'] = [ordered[i] for i in sorted(selected[:limit])]
    report['passage_sequences'] = len(first_by_passage)
    report['pruning_rule'] = 'best_per_passage_sequence_then_score'
    if not ordered:
        report['reasons'].append('NO_REACHABLE_CANDIDATE')
    _associate(report, previous, space)
    return report


def _associate(report, previous, space):
    """Match forward polylines and entrance intervals within one context."""
    branches = report['branches']
    old = previous['branches'] if previous and previous['context_id']==report['context_id'] else []
    h = space.grid.step
    def prefix(path):
        length = 0.
        points = [path[0]]
        for p,q in zip(path,path[1:]):
            ds = math.dist(p,q)
            length += ds
            points.append(q)
            if length >= 4*space.radius:
                break
        return points
    options = []
    for i,b in enumerate(branches):
        for prior in old:
            if prior['endpoint_kind'] != b['endpoint_kind']:
                continue
            # Include the actually crossed passages for baseline candidates too.
            def intervals(branch, trace):
                return [trace['entrances'][k]['ends'] for k in branch['passages']]
            new_runs, old_runs = intervals(b, report), intervals(prior, previous)
            if new_runs and old_runs and not any(
                    max(math.dist(p,q) for p,q in zip(a,c)) <= 2*h
                    for a in new_runs for c in old_runs):
                continue
            if bool(b['entrances']) != bool(prior['entrances']):
                continue
            if b['entrances'] and not any(
                    max(math.dist(p,q) for p,q in zip(report['entrances'][e]['ends'],
                                                      previous['entrances'][f]['ends'])) <= 2*h
                    for e in b['entrances'] for f in prior['entrances']):
                continue
            a,c = prefix(b['path']),prefix(prior['path'])
            pairs = [(p,min(other,key=lambda q:math.dist(p,q)))
                     for path,other in ((a,c),(c,a)) for p in path]
            distance = max(math.dist(p,q) for p,q in pairs)
            if distance <= 2*h and all(space.allowed(q) and space.allowed(p)
                                       and space.edge(p,q) is not None for p,q in pairs):
                options.append((distance,math.dist(b['endpoint'],prior['endpoint']),prior['id'],i))
    assigned, used = set(), set()
    for distance, _, key, i in sorted(options):
        if key not in used and i not in assigned:
            branches[i].update(id=key, match_distance=distance)
            assigned.add(i)
            used.add(key)
    for i,b in enumerate(branches):
        if i not in assigned:
            key = stable_hash([report['context_id'], report['time'], b['path']])
            b.update(id=key, match_distance=None)
