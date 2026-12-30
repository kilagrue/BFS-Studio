"""Check shared material interfaces, pose quality and contact recovery."""
import json
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
model = json.loads(demo.with_suffix('.bfsu').read_text())
units = model['units']
chain = ('thumbPad1','web','webPalm','indexPad0')
faces = [k for k,v in units.items() if v.get('flesh') in chain]
for a,b in zip(chain,chain[1:]):
    shared = set(units[a]['points']) & set(units[b]['points'])
    assert len(shared)==4
    assert not any(set(units[k]['points'])==shared for k in faces)

def execute(requests):
    raw = subprocess.check_output([sys.argv[1]],cwd=demo.parent,text=True,
                                  input=''.join(json.dumps(x)+'\n' for x in requests))
    return list(map(json.loads,raw.splitlines()))

load = json.loads(demo.read_text().splitlines()[0])
_,top = execute([load,dict(op='skinTopology',faces=faces)])
assert len(top['result']['components'])==1 and not top['result']['nonManifoldEdges']
raw = (Path(sys.argv[3]).read_bytes() if len(sys.argv)>3 else
       subprocess.check_output([sys.argv[1]],cwd=demo.parent,input=demo.read_bytes()))
loaded,*frames = map(json.loads,raw.splitlines())
assert loaded['ok'] and len(frames)==31
contacts = set()
for frame in frames:
    assert frame['ok'],frame.get('error')
    r = frame['result']
    assert r['converged'] and not r['rigidEvents'] and not r['boneContactSteps']
    assert r['peakResidualMM']<=.00005
    for name,cell in r['flesh'].items():
        limit = units[name]['material'].get('cornerFloor',.2)
        assert cell['minCornerJacobian'] >= limit-1e-4
        assert cell['relativeError'] < 1e-4
    for e in r['fleshEvents']:
        contacts.add(frozenset((e['a'],e['b'])))
assert contacts == {frozenset(('indexSide','thumbPad3'))}
assert not r['contactSteps']
# Same pose, with and without the material bound.
pose = dict(op='deform',controls=frames[14]['result']['chain']['controls'])
for key in ('web','webPalm'):
    del units[key]['material']['cornerFloor']
_,active,_,free = execute([load,pose,dict(op='create',revision=1,model=model),pose])
assert active['result']['converged']
assert active['result']['flesh']['web']['minCornerJacobian'] >= .1799
assert free['result']['flesh']['web']['minCornerJacobian'] < .15
units['web']['material']['cornerFloor']=1.1
assert not execute([dict(op='create',revision=0,model=model)])[0]['ok']
