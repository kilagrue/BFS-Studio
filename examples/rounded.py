"""Build tapered fingertip layers along each distal phalanx."""
import json
from math import dist
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'reinforced.bfsu').read_text())
points,units = model['points'],model['units']
for key in list(units):
    if units[key].get('flesh')=='indexTip':
        del units[key]
for key in units.pop("indexTip")["points"]:
    if not key.endswith("Tip"):
        continue
    del points[key]

profile = [(1.25,.94),(2.48,.68),(3.65,.34)]
for digit in ('index','middle','ring','little','thumb'):
    bone = digit+'Bone3'
    keys = units[bone]['points']
    a,b = [points[k] for k in keys[:2]]
    axis = [(y-x)/dist(a,b) for x,y in zip(a,b)]
    base = [keys[j] for j in (1,2,6,5)]
    center = [sum(v)/4 for v in zip(*(points[k] for k in base))]
    scale = dist(points[base[0]],points[base[3]])/16
    lower = base
    parent = None
    for level,(depth,radius) in enumerate(profile):
        name = digit+'Cap'+str(level)
        upper = [name+'P'+str(j) for j in range(4)]
        for src,dst in zip(base,upper):
            points[dst] = [c+radius*(x-c)+depth*scale*n
                           for c,x,n in zip(center,points[src],axis)]
        ids = lower+upper
        cell = dict(type='softHex',points=ids,bone=bone,density=1050,
                    material=dict(frequencyHz=18,dampingRatio=.8,strainLimit=.25))
        if parent:
            cell['under'] = parent
        units[name] = cell
        faces = ['0154','1265','2376','3047']
        if level==len(profile)-1:
            faces.append('4567')
        for face in faces:
            units[name+'Skin'+face] = dict(type='quad',flesh=name,
                                           points=[ids[int(j)] for j in face])
        lower,parent = upper,name
(root/'rounded.bfsu').write_text(json.dumps(model,indent=2))
(root/'rounded.jsonl').write_text((root/'reinforced.jsonl').read_text().replace('reinforced.bfsu','rounded.bfsu'))
