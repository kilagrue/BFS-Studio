import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, grow, press, export = map(json.loads, demo.read_text().splitlines())


def run(*requests):
    payload = ''.join(json.dumps(r)+'\n' for r in requests)
    lines = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                                    input=payload, text=True).splitlines()
    assert len(lines) == len(requests)
    return list(map(json.loads, lines))


move = dict(op='deform', controls={'move': {'mm': 2}})
step = dict(press, op='step', revision=2, dt=1/60)
rows = run(load, *(dict(grow, layers=n) for n in (0, 1.5, 33)),
           grow, export, press, move, step)
assert all(not r['ok'] and r['revision'] == 1 for r in rows[1:4])
assert all(r['ok'] for r in rows[4:]), rows[-1]
report, saved, hit, moved, dynamic = [r['result'] for r in rows[4:]]
model = saved['model']
generated = report['generated']
layers = generated['byLayer']
assert generated['newPoints'] == 54 and len(layers) == 3
for i, layer in enumerate(layers):
    assert len(layer) == 8
    for j, name in enumerate(layer):
        c = model['units'][name]
        if i:
            assert c['under'] == layers[i-1][j]
            assert model['units'][c['under']]['points'][4:] == c['points'][:4]
        if j:
            prev = model['units'][layer[j-1]]
            assert len(set(prev['points']) & set(c['points'])) == 4
        for key in c['points']:
            x,y,z = model['points'][key]
            assert math.dist(moved['points'][key], [x+2,y,z]) < 1e-4
for key, tip in generated['outerPoints'].items():
    assert abs(math.dist(model['points'][key], model['points'][tip])-10)<1e-4
assert moved['boneContacts'] == []
assert hit['converged'] and dynamic['converged'] and dynamic['boneContactSteps']
assert [c['bone'] for c in hit['boneContacts']] == ['press']
assert hit['boneContacts'][0]['flesh'] == layers[-1][3]
assert run(dict(op='create', revision=0, model=model), press)[1]['result'] == hit
for field, value in [('under', layers[0][1]), ('bone','base1'), ('under',None)]:
    key = layers[1][0]
    bad = dict(model['units'][key])
    if value is None:
        del bad[field]
    else:
        bad[field] = value
    patch = dict(op='patch',revision=2,changes={'units': {key:bad}})
    rejected, unchanged = run(load,grow,patch,export)[-2:]
    assert not rejected['ok'] and unchanged['result']==saved
