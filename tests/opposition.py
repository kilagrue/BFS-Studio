"""Verify five simultaneous branches in one articulated model."""
import json
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
raw = subprocess.check_output([sys.argv[1]], cwd=demo.parent, input=demo.read_bytes())
load, *frames = map(json.loads,raw.splitlines())
assert load['ok'] and len(frames)==31
assert load['result']['counts']==dict(bone=35,flesh=20,skin=100)
for frame in frames:
    assert frame['ok'], frame.get('error')
    r = frame['result']
    assert r['converged'] and r['peakResidualMM'] <= .00005
    assert min(p['minCornerJacobian'] for p in r['flesh'].values()) > .2
    c = r['chain']
    assert len(c['controls'])==15 and len(c['joints'])==16 and len(c['lastStepTendons'])==6
    assert len(c['massMatrixKgM2'])==16
assert max(abs(x) for v in c["controls"].values() for k,x in v.items() if k.startswith("deg")) < 1
peak = frames[13]['result']['chain']
assert min(x for v in peak["controls"].values() for k,x in v.items() if k.startswith("deg")) > 15
assert any(f['result']['contactSteps'] for f in frames)
assert any({hit['a'],hit['b']} == {'littlePad0','littlePad3'} and hit['depthMM']>0
           for frame in frames for hit in frame['result']['fleshContacts'])
def tip(r, digit):
    p = r['points']
    return [(a+b)/2 for a,b in zip(p[digit+'Bone32'],p[digit+'Bone36'])]

assert all(not f['result']['rigidEvents'] for f in frames)
mid = frames[14]['result']
assert 25 < mid['chain']['controls']['thumb1']['degB'] < 35
assert abs(tip(mid,'thumb')[2]-tip(mid,'index')[2]) < 3
assert tip(mid,'thumb')[2]-tip(frames[0]['result'],'thumb')[2] > 75
assert all(abs(x-y)<1 for x,y in zip(tip(r,'thumb'),tip(frames[0]['result'],'thumb')))
