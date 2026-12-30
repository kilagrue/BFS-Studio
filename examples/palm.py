"""Join four metacarpal pads and build a shared dorsal sheet."""
from collections import defaultdict
import json
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'pinch.bfsu').read_text())
points, units = model['points'], model['units']
digits = ('index','middle','ring','little')
faces = ('0321','4567','1265','2376','3047','0154')
layers = []

def tissue(name, ids, host, other=None):
    cell = dict(type='softHex', bone=host, points=ids, density=1050,
                material=dict(frequencyHz=18,dampingRatio=.8))
    if other:
        cell['secondBone'] = other
    units[name] = cell

for digit in digits:
    bone = digit+'Bone0'
    ids = []
    for offset in (0,4):
        left,right = units[bone]['points'][offset:offset+2]
        for k,inset in ((left,2),(right,-2)):
            x,y,z = points[k]
            points[k+'Back'] = [x+inset,y-4,z]
        ids.extend([left+'Back',right+'Back',right,left])
    tissue(digit+'Back',ids,bone)

for suffix in ('Pad0','Back'):
    cells = [d+suffix for d in digits]
    for left,right in zip(digits,digits[1:]):
        ids = units[left+suffix]['points'][4:]+units[right+suffix]['points'][:4]
        name = left+'Bridge'+suffix
        tissue(name,ids,left+'Bone0',right+'Bone0')
        cells.append(name)
    layers.extend(cells)

# Build only boundary skin. Never cover a seam or a bone attachment.
for key,u in list(units.items()):
    if u.get('flesh') in layers:
        del units[key]
owners = defaultdict(list)
anchors = {k for d in digits for k in units[d+'Bone0']['points']}
for name in layers:
    for face in faces:
        ids = [units[name]['points'][int(i)] for i in face]
        owners[frozenset(ids)].append((name,face,ids))
for vertices, entries in owners.items():
    if len(entries)==1 and not vertices <= anchors:
        name,face,ids = entries[0]
        units[name+'Skin'+face] = dict(type='quad',flesh=name,points=ids)
(root/'palm.bfsu').write_text(json.dumps(model,indent=2))
(root/'palm.jsonl').write_text((root/'pinch.jsonl').read_text().replace('pinch.bfsu','palm.bfsu'))
