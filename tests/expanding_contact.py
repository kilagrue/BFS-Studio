"""Lateral expansion must discover a wall outside the initial candidate set."""
import json
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
model = json.loads((root/'examples/press.bfsu').read_text())
keys = []
for z in (1,11):
    for x,y in [(20.4,-5),(24,-5),(24,25),(20.4,25)]:
        key = 'wall'+str(len(keys))
        keys.append(key)
        model['points'][key] = [x,y,z]
model['units']['wall'] = dict(type='rigidHex',density=1000,points=keys)
strokes = [0,3,4,5,6]
commands = [dict(op='create',revision=0,model=model)]
commands.extend(dict(op='deform',controls={'slide':{'mm':mm}}) for mm in strokes)
raw = subprocess.check_output([Path(sys.argv[1]).resolve()],text=True,
                              input=''.join(json.dumps(v)+'\n' for v in commands))
load,*rows = map(json.loads,raw.splitlines())
assert load['ok'] and len(rows)==len(strokes)
left = []
for mm,row in zip(strokes,rows):
    assert row['ok'],row
    r = row['result']
    assert r['converged'] and r['penetrationMM']<1e-4
    for k in ('p21','p22'):
        assert abs(r['points'][k][0]-(20.4 if mm else 20))<1e-4
    left.append(r['points']['p20'][0])
assert all(b<a for a,b in zip(left,left[1:]))
