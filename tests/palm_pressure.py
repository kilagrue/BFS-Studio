"""Connected skin and lateral displacement under an isolated central load."""
import json
from pathlib import Path
import subprocess
import sys

m = json.loads(Path(sys.argv[2]).read_text())
units = m['units']
requests = [dict(op='create',revision=0,model=m)]
for suffix in ('Pad0','Back'):
    faces = [key for key,u in units.items() if u.get('flesh','').endswith(suffix)
             and not key.startswith('thumb')]
    requests.append(dict(op='skinTopology',faces=faces))
    requests.append(dict(op='skinTopology',faces=[k for k in faces if 'Bridge' not in k]))
requests.extend(dict(op='skinTopology',faces=bad)
                for bad in ([],['indexBone0'],[faces[0],faces[0]],['missing']))
ids = []
points = {}
for z in (-13,-3):
    for x,y in [(-60,11.8),(-25,11.8),(-25,16),(-60,16)]:
        k = 'press'+str(len(ids))
        ids.append(k)
        points[k] = [x,y,z]
block = dict(type='rigidHex',points=ids,density=1000)
requests.extend([dict(op='patch',revision=1,changes=dict(points=points,units=dict(press=block))),
                 dict(op='deform',controls={})])
raw = subprocess.check_output([sys.argv[1]],text=True,
                              input=''.join(json.dumps(c)+'\n' for c in requests))
rows = list(map(json.loads,raw.splitlines()))
assert len(rows)==len(requests) and rows[0]['ok']
for i in (1,3):
    layer = rows[i]['result']
    assert len(layer['components'])==1 and not layer['nonManifoldEdges']
    assert len(layer['components'][0])==23
    assert len(rows[i+1]['result']['components'])==4
assert all(not row['ok'] for row in rows[5:9])
assert rows[-2]['ok']
r = rows[-1]['result']
assert r['converged'] and r['penetrationMM']<1e-4
assert {h['flesh'] for h in r['boneContacts']}=={'middlePad0'}
assert r['points']['middlePad02'][1]<11.9
assert all(r['points'][k][1]>12.05 for k in ('indexPad06','ringPad02'))
if len(sys.argv)>3:
    Path(sys.argv[3]).write_text(json.dumps(dict(palmar=rows[1]['result'],
        dorsal=rows[3]['result'],contacts=r['boneContacts'],residualMM=r['penetrationMM'],
        displacementYMM={k:p[1]-m['points'][k][1] for k,p in r['points'].items()
                         if 'Pad0' in k}),indent=2))
