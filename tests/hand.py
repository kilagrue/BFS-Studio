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
    assert len(c['controls'])==15 and len(c['lastStepTendons'])==5
    assert len(c['massMatrixKgM2'])==15
assert max(abs(v['deg']) for v in c['controls'].values()) < 1
peak = frames[13]['result']['chain']
assert min(v['deg'] for v in peak['controls'].values()) > 15
assert any(f['result']['contactSteps'] for f in frames)
assert any({hit['a'],hit['b']} == {'littlePad0','littlePad3'} and hit['depthMM']>0
           for frame in frames for hit in frame['result']['fleshContacts'])
