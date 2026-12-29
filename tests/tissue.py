import json
from pathlib import Path
import subprocess
import sys

model = json.loads(Path(sys.argv[2]).read_text())


def run(model):
    def step(mm):
        return dict(op='step', revision=1, controls={'slide': {'mm': mm}}, dt=1/60)

    requests = [dict(op='create', revision=0, model=model),
                dict(op='deform', controls=step(3)['controls']),
                step(3), step(0), step(0), step(0)]
    data = ''.join(json.dumps(r)+'\n' for r in requests)
    return list(map(json.loads, subprocess.check_output(
        [sys.argv[1]], input=data, text=True).splitlines()))


rows = run(model)
assert all(r['ok'] for r in rows), rows
static, dynamic = [r['result'] for r in rows[1:3]]
assert static['boneContacts'] == [dict(bone='press', flesh='pad0', depthMM=1)]
assert dynamic['boneContactSteps'] > 0
for r in (static, dynamic):
    assert r['converged'] and r['penetrationMM'] < 1e-4
    assert r['points']['p202'][2] > 10.1
    for key in model['units']['press']['points']:
        x,y,z = model['points'][key]
        assert r['points'][key] == [x,y,z-3]
    # The pad extends outside the punch. Verify a separating plane
    # through the sloped top at the actual leading edge x=1.
    left, right = (r['points'][k] for k in ('p002','p102'))
    slope = (right[2]-left[2])/(right[0]-left[0])
    def height(x):
        return left[2]+slope*(x-left[0])
    for key in model['units']['pad0']['points']:
        x, _, z = r['points'][key]
        assert z <= height(x)+1e-4
    for key in model['units']['press']['points']:
        x, _, z = r['points'][key]
        assert z >= height(x)-1e-4
    assert abs(height(1)-9)<1e-4
    for c in r['flesh'].values():
        assert abs(c['volumeMM3'] - 1000) < .1

material = model['units']['pad1']['material']
material['frequencyHz'] = 3
other = run(model)
assert abs(other[-1]['result']['points']['p202'][2] -
           rows[-1]['result']['points']['p202'][2]) > .001
material['frequencyHz'] = -1
assert not run(model)[0]['ok']
material['frequencyHz'] = 9
model['units']['press']['material'] = material
assert not run(model)[0]['ok']

# A tetrahedral obstacle uses the same contact path.
model = json.loads(Path(sys.argv[2]).read_text())
model['units']['press'].update(type='rigidTet', points=['t0','t1','t3','t4'])
tet = run(model)[1]['result']
assert tet['converged'] and tet['boneContacts'][0]['bone'] == 'press'
assert tet['points']['t4'] == [1,1,14]
