"""Generate an original three-link contact fixture in BFS-Units millimetres."""
import json
import math
from pathlib import Path

root = Path(__file__).resolve().parent
points, units, rig = {}, {}, {}
names = ["MCP", "PIP", "DIP"]


def prism(name, xy, width=12, shared=None):
    ids = []
    for z in (0, width):
        for x, y in xy:
            key = name + str(len(ids))
            if shared and len(ids) in shared:
                key = shared[len(ids)]
            assert points.setdefault(key, [x, y, z]) == [x, y, z]
            ids.append(key)
    return ids


parent = None
for i, (x, end, depth, thickness) in enumerate([(0,42,9,6),(42,67,8,5),(67,85,7,6.5)]):
    bone, pad = f"bone{i}", f"pad{i}"
    shared = {3: prev[2], 7: prev[6]} if parent else {}
    prev = prism(bone, [(x+1,-depth),(end-1,-depth),(end,0),(x,0)], shared=shared)
    units[bone] = dict(type="rigidHex", points=prev, density=1800)
    units[names[i]] = dict(type="hinge", points=[prev[3]], rotation=[0,0,1])
    rig[bone] = dict(parent=parent, joint=names[i])
    parent = bone
    ids = prism(pad, [(x,0),(end,0),(end-3,thickness),(x+3,thickness)],
                shared={0:prev[3],1:prev[2],4:prev[7],5:prev[6]})
    units[pad] = dict(type="softHex", bone=bone, points=ids, density=1050,
                      material=dict(frequencyHz=18,dampingRatio=.8))
    for j, face in enumerate(["0321","4567","1265","2376","3047"]):
        units[f"skin{i}_{j}"] = dict(type="quad", flesh=pad,
                                      points=[ids[int(k)] for k in face])

stop = prism("block", [(53,42),(84,42),(84,51),(53,51)], 16)
for key in stop:
    points[key][2] -= 2
units["block"] = dict(type="rigidHex", points=stop, density=1200)
model = dict(format="BFS-Units/1", points=points, units=units, rig=rig)
(root/"finger.bfsu").write_text(json.dumps(model, indent=2)+"\n")
with (root/"finger.jsonl").open("w") as out:
    print(json.dumps(dict(op="load", revision=0, file="finger.bfsu")),file=out)
    for i in range(81):
        u = min(i, 80-i, 30)/30
        flex = .5-.5*math.cos(math.pi*u)
        controls = {k:dict(deg=a*flex) for k,a in zip(names,[15,25,15])}
        print(json.dumps(dict(op="step",revision=1,dt=1/60,controls=controls)),file=out)
