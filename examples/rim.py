"""Wrap the radial and ulnar metacarpal faces with deformable tissue."""
import json
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'palm.bfsu').read_text())
points, units = model['points'], model['units']
for digit, start, width in [('index',0,-3),('little',4,4)]:
    host = digit+'Bone0'
    side = units[host]['points'][start:start+4]
    if digit == 'index':
        # Offset the entire radial plane linearly, keeping the MCP pivot at x=0.
        for k in side + ['indexPad02','indexPad03','indexBone00Back','indexBone01Back']:
            points[k][2] -= points[k][0]*3/78
    outer = []
    for key in side:
        x,y,z = points[key]
        outer.append(key+'Rim')
        points[outer[-1]] = [x,y,z+width]
    ids = outer+side if start==0 else side+outer
    name = digit+'Rim'
    units[name] = dict(type='softHex',bone=host,points=ids,density=1050,
                       material=dict(frequencyHz=18,dampingRatio=.8))
    for face in ('0321' if start==0 else '4567','0154','1265','2376','3047'):
        units[name+'Skin'+face] = dict(type='quad',flesh=name,
                                       points=[ids[int(k)] for k in face])
(root/'rim.bfsu').write_text(json.dumps(model,indent=2))
(root/'rim.jsonl').write_text((root/'palm.jsonl').read_text().replace('palm.bfsu','rim.bfsu'))
