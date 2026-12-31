"""Cover the two lateral faces of each phalanx in its own bone frame."""
import json
from pathlib import Path
from math import dist

root = Path(__file__).parent
model = json.loads((root/'dorsal.bfsu').read_text())
p,units = model['points'],model['units']
for digit in ('index','middle','ring','little','thumb'):
    for segment in range(1,4):
        bone = digit+'Bone'+str(segment)
        keys = units[bone]['points']
        a,b = p[keys[0]],p[keys[4]]
        normal = [(y-x)/dist(a,b) for x,y in zip(a,b)]
        for offset,sign,label in [(0,-1,'Low'),(4,1,'High')]:
            if digit=='index' and segment==3 and offset==0:
                continue  # Existing pinch pad indexSide.
            name = digit+'Flank'+label+str(segment)
            inner = keys[offset:offset+4]
            outer = [name+str(i) for i in range(4)]
            thickness = 1.4 if digit=='thumb' or (digit,label) in [('index','Low'),('little','High')] else .75
            if digit=="thumb" and segment==1 and sign>0:
                thickness = .42  # Narrow space beside the first web.
            center = [sum(axis)/4 for axis in zip(*(p[k] for k in inner))]
            for i,k in enumerate(outer):
                # Bevel the free perimeter away from hinge axes.
                p[k] = [.94*x+.06*y+sign*thickness*n for x,y,n in
                        zip(p[inner[i]],center,normal)]
            ids = inner+outer if sign>0 else outer+inner
            units[name] = dict(type='softHex',bone=bone,points=ids,density=1050,
                               material=dict(frequencyHz=18,dampingRatio=.8))
            for face in ('0321','4567','0154','1265','2376','3047'):
                nodes = [ids[int(i)] for i in face]
                if set(nodes)!=set(inner):
                    units[name+'Skin'+face] = dict(type='quad',flesh=name,points=nodes)
(root/'lateral.bfsu').write_text(json.dumps(model,indent=2))
(root/'lateral.jsonl').write_text((root/'dorsal.jsonl').read_text().replace('dorsal.bfsu','lateral.bfsu'))
