"""Palm boundary cycles, non-simple boundary and ulnar indentation."""
import json
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
model = json.loads(demo.read_text())
units = model['units']
faces = [k for k,u in units.items() if not k.startswith('thumb')
         and u.get('flesh','').endswith(('Rim','Back','Pad0'))]
a,b = next((a,b) for a in faces for b in faces
           if len(set(units[a]['points']) & set(units[b]['points']))==1)
points = {}
for z in (37.3,42):
    for x,y in [(-62,-7),(-22,-7),(-22,-1),(-62,-1)]:
        points['load'+str(len(points))] = [x,y,z]
block = dict(type='rigidHex',points=list(points),density=1000)
requests = [dict(op='load',revision=0,file=demo.name),
            dict(op='skinTopology',faces=faces),
            dict(op='skinTopology',faces=[a,b]),
            dict(op='patch',revision=1,changes=dict(points=points,units=dict(load=block))),
            dict(op='deform',controls={})]
out = subprocess.check_output([sys.argv[1]],cwd=demo.parent,text=True,
    input=''.join(json.dumps(r)+'\n' for r in requests))
rows = list(map(json.loads,out.splitlines()))
assert all(r['ok'] for r in rows), [r.get('error') for r in rows]
_,surface,branch,_,r = [x['result'] for x in rows]
assert len(surface['components'])==1 and len(faces)==56
assert not surface['nonManifoldEdges'] and not surface['irregularBoundaryVertices']
loops = surface['boundaryLoops']
assert [len(loop) for loop in loops]==[16,16]
assert {frozenset(edge) for edge in surface['boundaryEdges']} == {
    frozenset((v,loop[i-1])) for loop in loops for i,v in enumerate(loop)}
assert len(branch['irregularBoundaryVertices'])==1 and not branch['boundaryLoops']
assert r['converged'] and r['penetrationMM']<1e-4
assert {h['flesh'] for h in r['boneContacts']}=={'littleRim'}
delta = {k:p[2]-model['points'][k][2] for k,p in r['points'].items() if k.endswith('Rim')}
assert min(delta.values()) < -.1
if len(sys.argv)>3:
    Path(sys.argv[3]).write_text(json.dumps(dict(surface=surface,
        pressure=dict(residualMM=r['penetrationMM'],displacementZMM=delta,
                      contacts=r['boneContacts'])),indent=2))
