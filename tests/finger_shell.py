"""Closed distal skin, shared outer seams and sampled dynamic quality."""
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
model = json.loads(demo.with_suffix('.bfsu').read_text())
edges = Counter()
for unit in model['units'].values():
    if unit['type'] == 'quad':
        v = unit['points']
        edges.update(zip(v, v[1:]+v[:1]))
assert all(n == 1 for n in edges.values())
boundary = [(a,b) for a,b in edges if (b,a) not in edges]
assert len(boundary) == 4 and all(k.startswith('outer0_') for e in boundary for k in e)

load, *frames = map(json.loads, demo.read_text().splitlines())
checks = [dict(op='rigidContacts',controls=f['controls']) for f in frames]
payload = ''.join(json.dumps(x)+'\n' for x in [load,*frames,*checks])
rows = list(map(json.loads,subprocess.check_output(
    [Path(sys.argv[1]).resolve()],cwd=demo.parent,input=payload,text=True).splitlines()))
assert len(rows)==83 and all(r['ok'] for r in rows)
assert rows[0]['result']['counts']==dict(bone=7,flesh=13,skin=13)
assert all(not x['result']['contacts'] for x in rows[42:])
states = [x['result'] for x in rows[1:42]]
for r in states:
    assert r['converged'] and r['peakResidualMM'] < 1e-4
    assert all(c['minCornerJacobian']>.2 and c['relativeError']<1e-4
               for c in r['flesh'].values())
    assert len(r['skinAreas']) == 13
    assert all(v['areaRatio']>0 for v in r['skinAreas'].values())
    assert max(p[1] for k,p in r['points'].items() if k.startswith('outer'))<=46.0001
touch = [any(c['bone']=='stop' for c in r['boneContacts']) for r in states]
assert not touch[0] and all(touch[16:25]) and not touch[-1]
