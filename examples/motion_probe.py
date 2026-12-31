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


def read_gaps(result, duration):
    pair, samples = result['gapPair'], result['gapSamples']
    if (len(pair)!=2 or pair[0]==pair[1] or any(k not in result['flesh'] for k in pair)
            or not samples or len(samples)!=result['substeps']):
        raise ValueError('invalid gap pair or sample count')
    previous = 0
    for i,sample in enumerate(samples,1):
        end,dt = sample['endOffsetSeconds'],sample['stepSeconds']
        if (sample['substep']!=i or not math.isfinite(sample['gapMM']) or not dt>0
                or not math.isclose(previous+dt,end,abs_tol=1e-9)):
            raise ValueError('invalid gap sample')
        previous = end
    if not math.isclose(previous,duration,abs_tol=1e-9):
        raise ValueError('incomplete gap timeline')
    return dict(gapPair=pair,gapSamples=samples)


def analyze(rows, groups):
    rows = iter(rows)
    load = next(rows)
    if not load['ok']:
        raise ValueError(load['error'])
    if not groups or any(not names for names in groups.values()):
        raise ValueError('empty probe group')
    frames = []
    intervals, corrections = {}, {}
    has_corrections = None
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
        if has_corrections is None:
            has_corrections = 'correctionEvents' in r
        if has_corrections != ('correctionEvents' in r):
            raise ValueError('incomplete correction trace')
        if has_corrections:
            events = r['correctionEvents']
            keys = set()
            for event in events:
                key = (event['substep'],tuple(sorted((event['a'],event['b']))))
                if (key in keys or event['firstPass']<1 or event['passes']<1
                        or not 0 < event['peakDepthMM'] < math.inf):
                    raise ValueError('invalid correction record')
                keys.add(key)
            record_intervals(corrections,events,i,prior,r['timeS'],r['substeps'])
        gap = read_gaps(r,r['timeS']-prior) if 'gapSamples' in r else {}
        if 'gapPair' in r and not gap:
            raise ValueError('missing gap samples')
        prior = r['timeS']
        frames.append(dict(frame=i, timeS=prior, converged=r['converged'],
            substeps=r['substeps'], residualMM=r['peakResidualMM'],
            contactMS=duration, contacts=pairs, boneSteps=r['boneContactSteps'],
            rigidEvents=r.get('rigidEvents', []),
            groups={key:sample_group(r, names) for key,names in groups.items()}))
        frames[-1].update(gap)
        if has_corrections:
            frames[-1]['corrections'] = events
            frames[-1]['correctionMS'] = contacts(events)[0]
    if not frames:
        raise ValueError('no motion frames')
    runs = contact_runs(intervals)
    report = dict(format='BFS-MotionProbe/1', frames=frames, contactRuns=runs,
                contactGaps=contact_gaps(runs),
                longestPairContactMS=max((r['durationMS'] for r in runs),default=0),
                contactMS=sum(f['contactMS'] for f in frames),
                peakResidualMM=max(f['residualMM'] for f in frames),
                failedFrames=[f['frame'] for f in frames if not f['converged']],
                peakStrainFrames={g:max(frames,key=lambda f:abs(f['groups'][g]['strain']))['frame']
                                  for g in groups})

    if has_corrections:
        report['correctionRuns'] = contact_runs(corrections)
        report['correctionGaps'] = contact_gaps(report['correctionRuns'])
    return report


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('groups',type=Path,help='JSON object mapping group names to flesh IDs')
    args = parser.parse_args()
    report = analyze(map(json.loads,sys.stdin),json.loads(args.groups.read_text()))
    print(json.dumps(report,allow_nan=False,separators=(',',':')))
