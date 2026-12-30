"""Distal pulp and a coordinated pinch on the two-axis thumb hand."""
import json
import math
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'opposition.bfsu').read_text())
points, units = model['points'],model['units']
# Radial side of the distal phalanx, shared bone face.
base = units['indexBone3']['points'][:4]
rim = []
for key in base:
    x,y,z = points[key]
    points[key+'Side'] = [x,y,z-1.5]
    rim.append(key+'Side')
ids = rim+base
units['indexSide'] = dict(type='softHex',bone='indexBone3',points=ids,density=1050,
                          material=dict(frequencyHz=18,dampingRatio=.8))
for i,face in enumerate(['0321','1265','2376','0154','3047']):
    units['sideSkin'+str(i)] = dict(type='quad',flesh='indexSide',
                                   points=[ids[int(k)] for k in face])
# Distal end pad shares the terminal face of the rigid phalanx.
ids = []
for j in (1,5):
    low,high = 'indexBone3'+str(j),'indexBone3'+str(j+1)
    for key in (low,high):
        points[key+'Tip'] = [points[key][0]+3,*points[key][1:]]
    ids.extend([low,low+'Tip',high+'Tip',high])
units['indexTip'] = dict(type='softHex',bone='indexBone3',points=ids,density=1050,
                         material=dict(frequencyHz=18,dampingRatio=.8))
for i,face in enumerate(['0321','4567','1265','2376','0154']):
    units['tipSkin'+str(i)] = dict(type='quad',flesh='indexTip',
                                  points=[ids[int(k)] for k in face])
(root/'pinch.bfsu').write_text(json.dumps(model,indent=2))
load,*frames = map(json.loads,(root/'opposition.jsonl').read_text().splitlines())
strokes = dict(index=30,thumb=11,opponens=13.8,middle=8,ring=10,little=12)
with (root/'pinch.jsonl').open('w') as out:
    print(json.dumps(dict(load,file='pinch.bfsu')),file=out)
    for i,frame in enumerate(frames):
        level = math.sin(math.pi*.5*min(i/11,1,max(0,(25-i)/10)))**2
        for name,stroke in strokes.items():
            frame['tendons'][name]['pullMM'] = level*stroke
        print(json.dumps(frame),file=out)
