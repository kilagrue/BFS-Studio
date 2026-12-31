"""Verify actual soft contact, release, and whole-frame substep numbering."""
import json
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
raw = (Path(sys.argv[3]).read_bytes() if len(sys.argv) == 4 else
       subprocess.check_output([sys.argv[1]], cwd=demo.parent, input=demo.read_bytes()))
load, *frames = map(json.loads, raw.splitlines())
assert load['ok'] and len(frames) == 31
hits = []
for i, frame in enumerate(frames,1):
    assert frame['ok'], frame.get('error')
    r = frame['result']
    assert r['converged'] and r['peakResidualMM'] <= .00005
    assert not r['rigidEvents'] and not r['boneContactSteps']
    assert min(p['minCornerJacobian'] for p in r['flesh'].values()) > .2
    events = r['fleshEvents']
    if len(sys.argv)!=4 or 'correctionEvents' in r:
        def key(e):
            return (e['substep'],tuple(sorted((e['a'],e['b']))))
        corrections = r['correctionEvents']
        by_pair = {key(e):e for e in corrections}
        assert len(by_pair)==len(corrections)
        for e in corrections:
            assert 1<=e['substep']<=r['substeps']
            assert e['firstPass']>=1 and e['passes']>=1 and e['peakDepthMM']>0
            assert 0<e['stepSeconds']<=e['endOffsetSeconds']<=1/60+1e-12
        for e in events:
            hit = by_pair[key(e)]
            assert hit['firstPass']==1 and hit['peakDepthMM']>=e['depthMM']
            assert hit['endOffsetSeconds']==e['endOffsetSeconds']
    steps = [e['substep'] for e in events]
    assert sorted(steps) == steps
    assert len(set(steps)) == r['contactSteps']
    for e in events:
        assert 0 < e["stepSeconds"] <= e["endOffsetSeconds"] <= 1/60 + 1e-12
        assert 1 <= e['substep'] <= r['substeps'] and e['depthMM'] > 0
        assert {e['a'],e['b']} in ({'thumbPad3','indexSide'},{'thumbPad3','indexTip'})
        hits.append(i)
    last = [dict(a=e['a'],b=e['b'],depthMM=e['depthMM']) for e in events
            if e['substep']==r['substeps']]
    assert last == r['fleshContacts']
assert hits and min(hits)>1 and max(hits)<31
# Release within a frame must not erase an earlier impact.
assert any(f['result']['fleshEvents'] and not f['result']['fleshContacts'] for f in frames)
# This sequence contains both adaptive subdivision and a full frame of contact.
events = frames[14]['result']['fleshEvents']
assert abs(events[0]['endOffsetSeconds']-events[0]['stepSeconds']) < 1e-12
assert abs(events[-1]['endOffsetSeconds']-1/60) < 1e-12
assert abs(sum(e['stepSeconds'] for e in events)-1/60) < 1e-12
