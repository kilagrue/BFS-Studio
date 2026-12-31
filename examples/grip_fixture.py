"""Opposed copies of the actual three-layer index tip, on two bone sliders."""
import json
from pathlib import Path

root = Path(__file__).parent
src = json.loads((root/'rounded.bfsu').read_text())
points,units,rig = {},{},{}
for side,sign in [('left',1),('right',-1)]:
    for name,u in src['units'].items():
        if name!='indexBone3' and not name.startswith('indexCap'):
            continue
        copy = dict(u,points=[side+k for k in u['points']])
        for k in ('bone','under','flesh'):
            if k in u:
                copy[k] = side+u[k]
        for key in u['points']:
            x,y,z = src['points'][key]
            points[side+key] = [sign*(x-87),sign*(y+2.5),z+26]
        units[side+name] = copy
    bone = side+'indexBone3'
    anchor = units[bone]['points'][0]
    units[side] = dict(type='slider',axis=[sign,0,0],origin=points[anchor],points=[anchor])
    rig[bone] = dict(parent=None,joint=side)
model = dict(format=src['format'],points=points,units=units,rig=rig)
(root/'grip.bfsu').write_text(json.dumps(model,indent=2))
