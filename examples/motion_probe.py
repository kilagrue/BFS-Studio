"""Summarize continuous BFS-Units motion for offline viewers and AI clients."""
import argparse
import json
import math
import sys
from pathlib import Path


def contacts(events):
    # Several pairs can share a substep. Count its duration once for the hand
    # and once per distinct pair, even if a pair has multiple contact points.
    steps, pairs = {}, {}
    for event in events:
        k, dt = event['substep'], event['stepSeconds']
        if dt <= 0 or steps.setdefault(k, dt) != dt:
            raise ValueError('inconsistent contact duration')
        pair = tuple(sorted((event['a'], event['b'])))
        pairs.setdefault(pair, set()).add(k)
    return (1000*sum(steps.values()),
            [dict(cells=pair, durationMS=1000*sum(steps[k] for k in keys))
             for pair, keys in sorted(pairs.items())])


def contact_runs(intervals):
    """Merge adjacent solver samples only for the same unordered pair."""
    runs = []
    for pair, spans in sorted(intervals.items()):
        active = None
        for (first,last), (frame,step) in sorted(spans.items()):
            if active is not None and first < active['endS']-1e-9:
                raise ValueError('overlapping contact intervals')
            if active is None or not math.isclose(first,active['endS'],rel_tol=0,abs_tol=1e-9):
                active = dict(cells=pair,startS=first,firstFrame=frame,
                              firstSubstep=step,substeps=0)
                runs.append(active)
            active.update(endS=last,lastFrame=frame,lastSubstep=step,
                          durationMS=1000*(last-active['startS']))
            active['substeps'] += 1
    return sorted(runs,key=lambda x:x['startS'])


def continuity(runs):
    """Union selected contact pairs. Only count gaps bracketed by contact."""
    spans, gaps = [], []
    for run in sorted(runs, key=lambda r:r['startS']):
        start, end = run['startS'], run['endS']
        if not (-1e-9 <= start < end and math.isfinite(end)):
            raise ValueError('invalid contact run')
        if not spans or start > spans[-1]['endS'] + 1e-9:
            if spans:
                prev = spans[-1]
                gaps.append(dict(startS=prev['endS'], endS=start,
                                 durationMS=1000*(start-prev['endS']),
                                 beforeFrame=prev['lastFrame'], beforeSubstep=prev['lastSubstep'],
                                 resumeFrame=run['firstFrame'], resumeSubstep=run['firstSubstep']))
            spans.append({k:run[k] for k in ('startS','endS','firstFrame','firstSubstep',
                                             'lastFrame','lastSubstep')})
        elif end > spans[-1]['endS']:
            spans[-1].update(endS=end,lastFrame=run['lastFrame'],lastSubstep=run['lastSubstep'])
    for span in spans:
        span['durationMS'] = 1000*(span['endS']-span['startS'])
    return dict(spans=spans, gaps=gaps, contactMS=sum(s['durationMS'] for s in spans),
                longestMS=max((s['durationMS'] for s in spans),default=0),
                gapMS=sum(g['durationMS'] for g in gaps))


def contact_gaps(runs):
    pairs = {}
    for r in runs:
        pairs.setdefault(tuple(sorted(r['cells'])),[]).append(r)
    return sorted((dict(cells=pair,**gap) for pair,group in pairs.items()
                   for gap in continuity(group)['gaps']),key=lambda g:g['startS'])


def record_intervals(intervals, events, frame, prior, time, count):
    offsets = {}
    for e in events:
        k,dt,end = e['substep'],e['stepSeconds'],e['endOffsetSeconds']
        start = end-dt
        if not (1<=k<=count and dt>0 and start>=-1e-9 and end<=time-prior+1e-9):
            raise ValueError('invalid contact interval')
        if offsets.setdefault(k,(start,end))!=(start,end):
            raise ValueError('inconsistent substep timing')
        pair = tuple(sorted((e['a'],e['b'])))
        intervals.setdefault(pair,{})[(prior+start,prior+end)] = (frame,k)
    previous = 0
    for k,(start,end) in sorted(offsets.items()):
        if start < previous-1e-9:
            raise ValueError('overlapping solver substeps')
        previous = end


def sample_group(r, names):
    cells = r['flesh']
    worst = min(names, key=lambda k: cells[k]['minCornerJacobian'])
    strain, owner, edge = max(
        ((cells[k]['edgeStrain'][side], k, cells[k]['edgeStrain'][side+'Edge'])
         for k in names for side in ('min','max')), key=lambda t: abs(t[0]))
    return dict(minQuality=cells[worst]['minCornerJacobian'], worstCell=worst,
                worstCorner=cells[worst]['worstCorner'], strain=strain,
                strainCell=owner, edge=edge, edgePoints=[r['points'][p] for p in edge],
                volumeError=max(abs(cells[k]['relativeError']) for k in names),
                strainExcess=max(cells[k].get('strainExcess', 0) for k in names))


def analyze(rows, groups):
    rows = iter(rows)
    load = next(rows)
    if not load['ok']:
        raise ValueError(load['error'])
    if not groups or any(not names for names in groups.values()):
        raise ValueError('empty probe group')
    frames = []
    intervals = {}
    prior = 0
    seeded = False
    for row in rows:
        i = len(frames)+1
        if not row['ok']:
            raise ValueError(f"frame {i}: {row['error']}")
        r = row['result']
        if not frames and not seeded and r.get('timeS')==0 and 'substeps' not in r:
            if not r.get('converged'):
                raise ValueError('invalid start pose')
            seeded = True
            continue
        if r['timeS'] <= prior:
            raise ValueError(f'non-increasing time at frame {i}')
        duration, pairs = contacts(r['fleshEvents'])
        if duration > (r['timeS']-prior)*1000+1e-6:
            raise ValueError(f'contact duration exceeds frame {i}')
        record_intervals(intervals,r['fleshEvents'],i,prior,r['timeS'],r['substeps'])
        prior = r['timeS']
        frames.append(dict(frame=i, timeS=prior, converged=r['converged'],
            substeps=r['substeps'], residualMM=r['peakResidualMM'],
            contactMS=duration, contacts=pairs, boneSteps=r['boneContactSteps'],
            rigidEvents=r.get('rigidEvents', []),
            groups={key:sample_group(r, names) for key,names in groups.items()}))
    if not frames:
        raise ValueError('no motion frames')
    runs = contact_runs(intervals)
    return dict(format='BFS-MotionProbe/1', frames=frames, contactRuns=runs,
                contactGaps=contact_gaps(runs),
                longestPairContactMS=max((r['durationMS'] for r in runs),default=0),
                contactMS=sum(f['contactMS'] for f in frames),
                peakResidualMM=max(f['residualMM'] for f in frames),
                failedFrames=[f['frame'] for f in frames if not f['converged']],
                peakStrainFrames={g:max(frames,key=lambda f:abs(f['groups'][g]['strain']))['frame']
                                  for g in groups})


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('groups',type=Path,help='JSON object mapping group names to flesh IDs')
    args = parser.parse_args()
    report = analyze(map(json.loads,sys.stdin),json.loads(args.groups.read_text()))
    print(json.dumps(report,allow_nan=False,separators=(',',':')))
