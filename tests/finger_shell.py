"""Closed distal skin, shared outer seams and sampled dynamic quality."""
from collections import Counter
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
model = json.loads(demo.with_suffix('.bfsu').read_text())
taper = demo.stem == 'finger_taper'
if taper:
    for name in ('shoulder', 'crown'):
        upper = model['units'][name]
        lower = model['units'][upper['under']]
        assert upper['points'][:4] == lower['points'][4:]
    assert model['units']['skin_tip']['flesh'] == 'crown'
contour = demo.stem == 'finger_contour'
oval = contour or demo.stem == 'finger_oval'
if oval:
    material = json.loads(demo.with_suffix('.skin.json').read_text())
    bindings = material['nailUV']
    assert len(bindings) == 6
    # A shared vertex must use the same material coordinate on either face.
    coords = {}
    for face, uv in bindings.items():
        unit = model['units'][face]
        assert unit['type'] == 'quad' and len(uv) == 4
        for key, pair in zip(unit['points'], uv):
            assert coords.setdefault(key, pair) == pair
            x, y, z = model['points'][key]
            assert y < 0 and pair == [(x-79.8)/7.5, z/4.6]
    assert len(coords) == 12
    for i in range(4):
        for j in range(12):
            face = model['units'][f'surface{i}_{j}']
            assert face['points'] == [f'rim{i}_{j}', f'rim{i}_{(j+1)%12}',
                                     f'rim{i+1}_{(j+1)%12}', f'rim{i+1}_{j}']
edges = Counter()
for unit in model['units'].values():
    if unit['type'] == 'quad':
        v = unit['points']
        edges.update(zip(v, v[1:]+v[:1]))
assert all(n == 1 for n in edges.values())
boundary = [(a,b) for a,b in edges if (b,a) not in edges]
prefix, size = ('rim0_',12) if oval else ('outer0_',4)
assert len(boundary) == size and all(k.startswith(prefix) for e in boundary for k in e)

load, *frames = map(json.loads, demo.read_text().splitlines())
checks = [dict(op='rigidContacts',controls=f['controls']) for f in frames]
payload = ''.join(json.dumps(x)+'\n' for x in [load,*frames,*checks])
rows = list(map(json.loads,subprocess.check_output(
    [Path(sys.argv[1]).resolve()],cwd=demo.parent,input=payload,text=True).splitlines()))
assert len(rows)==83 and all(r['ok'] for r in rows)
counts = dict(bone=7, flesh=15, skin=21) if taper else dict(bone=7, flesh=13, skin=13)
if oval:
    counts = dict(bone=7, flesh=33, skin=57)
assert rows[0]['result']['counts'] == counts
assert all(not x['result']['contacts'] for x in rows[42:])
states = [x['result'] for x in rows[1:42]]
for r in states:
    assert r['converged'] and r['peakResidualMM'] < 1e-4
    assert all(c['minCornerJacobian']>.2 and c['relativeError']<1e-4
               for c in r['flesh'].values())
    assert len(r['skinAreas']) == counts['skin']
    assert all(v['areaRatio']>0 for v in r['skinAreas'].values())
    assert max(p[1] for k,p in r['points'].items() if k.startswith(('outer', 'shoulder_', 'crown_', 'rim', 'cap_')))<=46.0001
touch = [any(c['bone']=='stop' for c in r['boneContacts']) for r in states]
assert not touch[0] and all(touch[16:25]) and not touch[-1]

if taper:
    invalid = [dict(frames[0], contactToleranceMM=v) for v in (-1, .001, True)]
    payload = ''.join(json.dumps(x)+'\n' for x in [load,*invalid,frames[0]])
    rows = list(map(json.loads,subprocess.check_output(
        [Path(sys.argv[1]).resolve()],cwd=demo.parent,input=payload,text=True).splitlines()))
    assert all(not x['ok'] for x in rows[1:4])
    assert rows[-1]['result'] == states[0]

if contour:
    assert len(material['creases']) == 10
    for seam in material['creases']:
        a,b = [model['units'][k]['points'] for k in seam['faces']]
        assert a[2:] == b[1::-1]
    for r in states:
        for name, area in r['skinAreas'].items():
            ids = model['units'][name]['points']
            assert len(area['edgeStrain']) == 4
            for a,b,e in zip(ids,ids[1:]+ids[:1],area['edgeStrain']):
                rest = math.dist(model['points'][a],model['points'][b])
                current = math.dist(r['points'][a],r['points'][b])
                assert abs(current/rest-1-e) < 2e-6
    for i in (0,1,2):
        def strain(frame):
            return states[frame]['skinAreas'][f'surface{i}_5']['edgeStrain'][1]
        assert abs(strain(0)) < .001 and strain(20) < -.01
        assert abs(strain(-1)) < .01
