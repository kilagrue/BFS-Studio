"""Isolate the actual index fingertip and compress it with a moving platen."""
from pathlib import Path
import json

root = Path(__file__).parent
m = json.loads((root/'rounded.bfsu').read_text())
u = {k:v for k,v in m['units'].items() if k=='indexBone3' or k.startswith('indexCap')}
p = {key:m['points'][key] for cell in u.values() for key in cell['points']}
stop = max(x for x,y,z in p.values())+.1
ids = []
for z in (-37,-15):
    for dx,y in [(0,-9),(3,-9),(3,4),(0,4)]:
        key = 'plate'+str(len(ids))
        p[key] = [stop+dx,y,z]
        ids.append(key)
u['plate'] = dict(type='rigidHex',points=ids,density=1000)
u['slide'] = dict(type='slider',origin=p[ids[0]],axis=[-1,0,0],points=ids[:1])
m.update(points=p,units=u,rig=dict(plate=dict(parent=None,joint='slide')))
(root/'cap_press.bfsu').write_text(json.dumps(m,indent=2))
requests = [dict(op='load',file='cap_press.bfsu',revision=0)]
for j in range(31):
    stroke = .5*max(0,min(j/9,1,(21-j)/9))
    requests.append(dict(op='step',revision=1,dt=1/60,contactToleranceMM=.00005,
                         controls=dict(slide=dict(mm=stroke))))
(root/'cap_press.jsonl').write_text(''.join(json.dumps(q)+'\n' for q in requests))
