"""Probe real pressure results and ensure simultaneous contacts count once."""
from pathlib import Path
import json
import subprocess
import sys

root = Path(__file__).resolve().parents[1]/'examples'
sys.path.insert(0,str(root))
from motion_probe import analyze, contacts

def hit(a,b,k):
    return dict(a=a,b=b,substep=k,stepSeconds=.001)

duration,pairs = contacts([hit('a','b',1),hit('b','a',1),
                           hit('a','c',1),hit('a','b',2)])
assert duration==2 and [p['durationMS'] for p in pairs]==[2,1]
try:
    contacts([hit('a','b',1),dict(hit('a','c',1),stepSeconds=.002)])
except ValueError:
    pass
else:
    raise AssertionError('conflicting substep lengths accepted')

def validate(rows,groups):
    report = analyze(rows,groups)
    frames = report['frames']
    assert len(frames)==31 and not report['failedFrames']
    assert report['peakResidualMM']<=.00005
    for frame,row in zip(frames,rows[1:]):
        r = row['result']
        for id,names in groups.items():
            item = frame['groups'][id]
            assert item['strainCell'] in names and item['worstCell'] in names
            assert item['edgePoints']==[r['points'][k] for k in item['edge']]
            assert item['minQuality']>0 and item['volumeError']<1e-4
            assert item['strainExcess']<=1e-4
            assert abs(item['strain'])==max(abs(r['flesh'][n]['edgeStrain'][s])
                                             for n in names for s in ('min','max'))
    for key,i in report['peakStrainFrames'].items():
        assert abs(frames[i-1]['groups'][key]['strain'])==max(
            abs(f['groups'][key]['strain']) for f in frames)
    return report

groups = json.loads((root/'rounded.probes.json').read_text())
raw = subprocess.check_output([Path(sys.argv[1]).resolve()],cwd=root,
                               input=(root/'cap_press.jsonl').read_bytes())
rows = list(map(json.loads,raw.splitlines()))
report = validate(rows,{'index':groups['index']})
assert report['contactMS']==0 and any(f['boneSteps'] for f in report['frames'])
for bad in [rows[:2]+rows[1:2],rows[:2]+[dict(ok=False,error='failed')]]:
    try:
        analyze(bad,{'index':groups['index']})
    except ValueError:
        pass
    else:
        raise AssertionError('invalid sequence accepted')
if len(sys.argv)>2:
    rows = list(map(json.loads,Path(sys.argv[2]).read_text().splitlines()))
    report = validate(rows,groups)
    assert not any(f['rigidEvents'] for f in report['frames'])
    print('Flesh contact (ms)',report['contactMS'])

# Real two-pad contact spans a frame boundary, then breaks and restarts.
raw = subprocess.check_output([Path(sys.argv[1]).resolve()],cwd=root,
                               input=(root/'rebound.jsonl').read_bytes())
rebound = analyze(map(json.loads,raw.splitlines()),{'pads':['lower','upper']})
runs = rebound['contactRuns']
assert [x['substeps'] for x in runs]==[7,3]
assert runs[0]['firstFrame']==3 and runs[0]['lastFrame']==4
assert runs[0]['endS'] < runs[1]['startS']
assert abs(rebound['longestPairContactMS']-7000/240)<1e-7
assert abs(rebound['contactMS']-10000/240)<1e-7

from motion_probe import continuity, contact_gaps
from hand_hold import pinch_diagnostics
import math

def sample(a,b,start,end,frame):
    return dict(cells=[a,b],startS=start/1000,endS=end/1000,firstFrame=frame,
                lastFrame=frame,firstSubstep=1,lastSubstep=2)

a = sample('thumbPad3','indexSide',1,3,1)
b = sample('indexSide','thumbPad3',4,6,2)
bridge = sample('indexCap0','thumbPad3',2,5,1)
other = sample('middlePad3','thumbPad3',2,7,1)
assert not continuity([])['gaps'] and not continuity([a])['gaps']
assert continuity([b,a,bridge,a])['contactMS']==5
assert not continuity([a,dict(b,startS=.003)])['gaps']
report = dict(contactRuns=[b,bridge,other,a])
pinch_diagnostics(report)
gap, = contact_gaps(report['contactRuns'])
assert gap['beforeFrame']==1 and gap['resumeFrame']==2
assert gap['beforeSubstep']==2 and gap['resumeSubstep']==1
assert math.isclose(gap['durationMS'],1)
assert report['pinchContinuity']['gapMS']==1
assert report['digitContinuity']['gapMS']==0
assert report['digitContinuity']['longestMS']==5
assert continuity([a,dict(b,firstFrame=1,lastFrame=1)])['gapMS']==1

# Two projection passes in one substep are not two intervals of contact.
from copy import deepcopy
demo = deepcopy(list(map(json.loads,raw.splitlines()))[:2])
r = demo[1]['result']
dt = r['timeS']/r['substeps']
event = dict(a='indexSide',b='thumbPad3',firstPass=3,passes=2,
             substep=1,stepSeconds=dt,endOffsetSeconds=dt,peakDepthMM=.02)
r['correctionEvents'] = [event]
trace = analyze(demo,{'pads':['lower','upper']})
assert trace['contactMS']==0 and math.isclose(trace['frames'][0]['correctionMS'],dt*1000)
assert len(trace['correctionRuns'])==1
r['correctionEvents'].append(dict(event,a=event['b'],b=event['a']))
try:
    analyze(demo,{'pads':['lower','upper']})
except ValueError as exc:
    assert 'correction' in str(exc)
else:
    raise AssertionError('duplicate pair correction accepted')
del r['correctionEvents']
assert 'correctionRuns' not in analyze(demo,{'pads':['lower','upper']})
