"""Five tendon chains on a fixed segmented palm, mm."""
import json
import math
from pathlib import Path

root = Path(__file__).parent
points, units, rig, joints, tendons = {}, {}, {}, {}, {}
digits = [
    ('index', 0, -26, 16, 0, [41, 24, 18]),
    ('middle', 3, -8, 16, 0, [45, 27, 19]),
    ('ring', 0, 10, 15, 0, [42, 25, 18]),
    ('little', -7, 27, 13, 0, [34, 19, 16]),
    ('thumb', -48, -50, 17, -48, [28, 28, 21]),
]

for name, x0, z0, width, tilt, lengths in digits:
    a = math.radians(tilt)
    c, s = math.cos(a), math.sin(a)
    def prism(label, xy, shared):
        keys = []
        for z in (-width/2, width/2):
            for x, y in xy:
                key = shared.get(len(keys), label+str(len(keys)))
                points.setdefault(key, [x0+c*x-s*z, y, z0+s*x+c*z])
                keys.append(key)
        return keys

    parent = None
    arms = {}
    x = -12 if tilt else -78-x0
    for i, length in enumerate([-x]+lengths):
        end = x+length
        bone, pad = name+'Bone'+str(i), name+'Pad'+str(i)
        d = 8 if i == 0 else 8-i
        shared = {3:prev[2], 7:prev[6]} if parent else {}
        prev = prism(bone, [(x+1,-d),(end-1,-d),(end,0),(x,0)], shared)
        units[bone] = dict(type='rigidHex', points=prev, density=1800)
        if parent:
            joint = name+str(i)
            units[joint] = dict(type='hinge', points=[prev[3]], rotation=[-s,0,c])
            rig[bone] = dict(parent=parent, joint=joint)
            spring = [.023,.015,.019][i-1]
            joints[joint] = dict(minDeg=0,maxDeg=[90,110,75][i-1],
                                 springNmPerRad=spring,dampingNmsPerRad=.045*spring)
            arms[joint] = 6-i
        elif name != 'index':
            rig[bone] = dict(parent='indexBone0', joint=None)
        parent = bone
        h = 12 if not i else 5
        ids = prism(pad, [(x,0),(end,0),(end-4,h),(x+4,h)],
                    {0:prev[3],1:prev[2],4:prev[7],5:prev[6]})
        units[pad] = dict(type='softHex', bone=bone, points=ids, density=1050,
                          material=dict(frequencyHz=18,dampingRatio=.8))
        for j, face in enumerate(['0321','4567','1265','2376','3047']):
            units[pad+'Skin'+str(j)] = dict(type='quad', flesh=pad,
                                            points=[ids[int(k)] for k in face])
        x = end
    tendons[name] = dict(momentArmsMM=arms,stiffnessNPerMM=.25)

model = dict(format='BFS-Units/1',points=points,units=units,rig=rig)
(root/'hand.bfsu').write_text(json.dumps(model,indent=2))
with (root/'hand.jsonl').open('w') as out:
    print(json.dumps(dict(op='load', revision=0, file='hand.bfsu')), file=out)
    for i in range(31):
        grip = math.sin(math.pi*min(i,24)/24)**2
        for key, stroke in zip(tendons,[46,47,48,49,20]):
            tendons[key]['pullMM'] = grip*stroke
        print(json.dumps(dict(op='driveChain',revision=1,dt=1/60,joints=joints,
                              inertiaMode='solid',stiffnessNPerMM={},tendons=tendons,
                              rigidCollision=True,fleshFeedback=True,
                              contactToleranceMM=.00005)),file=out)
