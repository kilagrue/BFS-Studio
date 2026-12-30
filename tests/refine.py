"""Verify material continuity, conservation and the same pinch after refinement."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
m = json.loads(demo.with_suffix('.bfsu').read_text())
units = m['units']
chain = ('thumbPad1','web','webInner','webPalmInner','webPalm','indexPad0')
skin = [k for k,v in units.items() if v.get('flesh') in chain]
for left,right in zip(chain,chain[1:]):
    face = set(units[left]['points']) & set(units[right]['points'])
    assert len(face)==4
    assert not any(set(units[k]['points'])==face for k in skin)
query = [dict(op='load',file=demo.with_suffix('.bfsu').name,revision=0),
         dict(op='skinTopology',faces=skin),
         dict(op='load',file='strain.bfsu',revision=1)]
out = subprocess.check_output([sys.argv[1]],cwd=demo.parent,text=True,
    input=''.join(json.dumps(r)+'\n' for r in query))
new, surface, base = [json.loads(x)['result'] for x in out.splitlines()]
assert len(surface['components'])==1
assert not surface['nonManifoldEdges'] and not surface['irregularBoundaryVertices']
for key in ('massKg','volumeMM3'):
    assert math.isclose(new[key],base[key],rel_tol=1e-7)
assert demo.read_text().splitlines()[1:] == (demo.parent/'strain.jsonl').read_text().splitlines()[1:]
raw = (Path(sys.argv[3]).read_bytes() if len(sys.argv)>3 else
       subprocess.check_output([sys.argv[1]],cwd=demo.parent,input=demo.read_bytes()))
load,*frames = map(json.loads,raw.splitlines())
assert load['ok'] and len(frames)==31
contacts = []
for i,frame in enumerate(frames,1):
    assert frame['ok'], frame.get('error')
    r = frame['result']
    assert r['converged'] and not r['rigidEvents'] and not r['boneContactSteps']
    assert r['peakResidualMM'] <= .00005
    if r['contactSteps']:
        contacts.append(i)
        assert r['fleshEvents']
    for e in r['fleshEvents']:
        assert {e['a'],e['b']}=={'thumbPad3','indexSide'}
    for k in chain[1:-1]:
        cell = r['flesh'][k]
        assert cell['minCornerJacobian'] >= .1799
        assert cell['relativeError'] <= 1e-4 and cell['strainExcess'] <= 1e-4
assert contacts==[14,15,16]
