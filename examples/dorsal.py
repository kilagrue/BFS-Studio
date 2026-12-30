"""Dorsal phalanx pads joined by deformable two-bone knuckle cells."""
import json
import math
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'refine.bfsu').read_text())
p,u = model['points'],model['units']
for digit in ('index','middle','ring','little','thumb'):
    prior = None
    for i in range(1,4):
        bone = digit+'Bone'+str(i)
        name = digit+'Dorsal'+str(i)
        keys = u[bone]['points']
        # Shorten only the dorsal ridge beside an interphalangeal pivot.
        for j in (0,1,4,5):
            if (j%4==0 and i==1) or (j%4==1 and i==3):
                continue
            k = keys[j]
            near,far = p[keys[0]],p[keys[1]]
            shift = 4 if j%4==0 else -4
            for v in (k,k+"Side"):
                if v in p:
                    p[v] = [x+shift*(b-a)/math.dist(near,far) for x,a,b in zip(p[v],near,far)]
        ids = []
        for offset in (0,4):
            a,b = keys[offset:offset+2]
            axis = [y-x for x,y in zip(p[a],p[b])]
            for k,shift in [(a,2),(b,-2)]:
                xyz = [x+shift*d/math.dist(p[a],p[b]) for x,d in zip(p[k],axis)]
                xyz[1] -= 4-.5*i
                p[k+'Outer'] = xyz
            ids.extend([a+'Outer',b+'Outer',b,a])
        u[name] = dict(type='softHex',bone=bone,points=ids,density=1050,
                       material=dict(frequencyHz=18,dampingRatio=.8))
        if prior:
            bridge = [k for o in (0,4) for k in
                      (prior[o+1],ids[o],ids[o+3],prior[o+2])]
            u[digit+'Knuckle'+str(i)] = dict(type='softHex',bone=digit+'Bone'+str(i-1),
                secondBone=bone,points=bridge,density=1050,material=dict(frequencyHz=18,dampingRatio=.8))
        prior = ids

# Keep the common faces internal, including the attachments to rigid cells.
faces = {}
for k,cell in u.items():
    if cell['type'] not in ('softHex','rigidHex'):
        continue
    for f in ('0321','4567','0154','1265','2376','3047'):
        keys = [cell['points'][int(j)] for j in f]
        faces.setdefault(frozenset(keys),[]).append((k,f,keys))
for owners in faces.values():
    k,f,keys = owners[0]
    if len(owners)==1 and ('Dorsal' in k or 'Knuckle' in k):
        u[k+'Skin'+f] = dict(type='quad',flesh=k,points=keys)
(root/'dorsal.bfsu').write_text(json.dumps(model,indent=2))
(root/'dorsal.jsonl').write_text((root/'refine.jsonl').read_text().replace('refine.bfsu','dorsal.bfsu'))
