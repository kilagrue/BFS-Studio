"""Check five continuous dorsal sheets and their deformation during pinch."""
import json
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
model = json.loads(demo.with_suffix('.bfsu').read_text())
base = json.loads((demo.parent/'refine.bfsu').read_text())
units = model['units']
for key,joint in base['units'].items():
    if joint['type'] in ('hinge','ball'):
        assert units[key]==joint
        for pivot in joint['points']:
            assert model['points'][pivot]==base['points'][pivot]
query = [dict(op='load', file=demo.with_suffix('.bfsu').name, revision=0)]
cells = []
for digit in ('index','middle','ring','little','thumb'):
    chain = [digit+k for k in ('Dorsal1','Knuckle2','Dorsal2','Knuckle3','Dorsal3')]
    cells.extend(chain)
    skin = [k for k,v in units.items() if v.get('flesh') in chain]
    assert len(skin)==19
    for left,right in zip(chain,chain[1:]):
        face = set(units[left]['points']) & set(units[right]['points'])
        assert len(face)==4
        assert not any(set(units[k]['points'])==face for k in skin)
    query.append(dict(op='skinTopology',faces=skin))
out = subprocess.check_output([str(Path(sys.argv[1]).resolve())],cwd=demo.parent,text=True,
    input=''.join(json.dumps(r)+'\n' for r in query))
assert len(out.splitlines())==6
for line in out.splitlines()[1:]:
    surface = json.loads(line)['result']
    assert len(surface['components'])==1
    assert not surface['nonManifoldEdges'] and not surface['irregularBoundaryVertices']
assert demo.read_text().splitlines()[1:] == (demo.parent/'refine.jsonl').read_text().splitlines()[1:]
raw = (Path(sys.argv[3]).read_bytes() if len(sys.argv)>3 else
       subprocess.check_output([str(Path(sys.argv[1]).resolve())],cwd=demo.parent,input=demo.read_bytes()))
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
    for k in cells:
        cell = r['flesh'][k]
        assert cell['minCornerJacobian'] >= .4
        assert abs(cell['relativeError']) <= 1e-4
        assert -.5 < cell['edgeStrain']['min'] <= cell['edgeStrain']['max'] < .6
assert contacts==[15]
