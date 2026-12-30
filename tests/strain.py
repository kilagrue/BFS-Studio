"""Check measured edge lengths independently of the material solver."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
raw = (Path(sys.argv[3]).read_bytes() if len(sys.argv)>3 else
       subprocess.check_output([sys.argv[1]],cwd=demo.parent,input=demo.read_bytes()))
load,*frames = map(json.loads,raw.splitlines())
assert load['ok'] and len(frames)==31
assert [i for i,f in enumerate(frames,1) if f['result']['contactSteps']] == [14,15,16]
model = json.loads(demo.with_suffix('.bfsu').read_text())
rest = model['points']
values = []
for row in frames:
    r = row['result']
    assert r['converged'] and not r['rigidEvents'] and not r['boneContactSteps']
    assert r['peakResidualMM'] <= .00005
    for hit in r['fleshEvents']:
        assert {hit['a'],hit['b']}=={'indexSide','thumbPad3'}
    for name in ('web','webPalm'):
        cell = r['flesh'][name]
        assert cell['minCornerJacobian'] >= .1799
        assert cell['strainExcess'] <= 1e-4
        ids = model['units'][name]['points']
        edges = [(ids[i],ids[i//4*4+(i+1)%4]) for i in range(8)]
        edges += [(ids[i],ids[i+4]) for i in range(4)]
        measured = [math.dist(r['points'][a],r['points'][b])/math.dist(rest[a],rest[b])-1
                    for a,b in edges]
        assert max(map(abs,measured)) <= .25011
        values.extend(measured)
assert min(values) < -.24 and max(values) > .24

# Two bone anchors prescribe a 20% length increase. An infeasible 10%
# bound must be reported, without moving either anchor to satisfy it.
tet = json.loads((demo.parent/'active.bfsu').read_text())
mat = dict(frequencyHz=18,dampingRatio=.8,strainLimit=.1)
tet['units']['upper']['material'] = mat
def execute(cmds):
    raw = subprocess.check_output([sys.argv[1]],text=True,
        input=''.join(json.dumps(c)+'\n' for c in cmds))
    return list(map(json.loads,raw.splitlines()))
create = dict(op='create',revision=0,model=tet)
_,resting,loaded = execute([create,dict(op='deform',controls={}),
                           dict(op='deform',controls={'slide':{'mm':4}})])
assert resting['result']['converged']
r = loaded['result']
assert not r['converged'] and r['flesh']['upper']['strainExcess'] >= .0999
assert math.isclose(math.dist(r['points']['a'],r['points']['b']),24,abs_tol=1e-5)
for invalid in (0,-1,1,'0.25'):
    mat['strainLimit'] = invalid
    assert not execute([create])[0]['ok']
