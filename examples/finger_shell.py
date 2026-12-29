"""Build a shared outer sleeve and a closed distal pad in millimetres."""
import json
import math
from pathlib import Path

root = Path(__file__).resolve().parent
points, units, rig = {}, {}, {}
joints = ["MCP", "PIP", "DIP"]
stations = [0, 42, 67, 85]


def ring(prefix, x, back, palm, radius):
    keys = []
    for i, (y, z) in enumerate([(back,-radius),(palm,-radius),(palm,radius),(back,radius)]):
        key = prefix + str(i)
        points[key] = [x,y,z]
        keys.append(key)
    return keys


def tissue(name, host, ids, face):
    units[name] = dict(type="softHex", bone=host, points=ids, density=1050,
                       material=dict(frequencyHz=14, dampingRatio=.8))
    units["skin_"+name] = dict(type="quad", flesh=name, points=[ids[i] for i in face])


outer = [ring(f"outer{i}_", x, -10, 5, 7) for i,x in enumerate([0,42,67,88])]
parent = None
for i, joint in enumerate(joints):
    bone = f"bone{i}"
    left = ring(f"base{i}_", stations[i], -7, 0, 4)
    if parent:
        # Only the two hinge-axis vertices are rigidly shared.
        for k in (1,2):
            del points[left[k]]
            left[k] = right[k]
    right = ring(f"end{i}_", stations[i+1], -7, 0, 4)
    units[bone] = dict(type="rigidHex", points=left+right, density=1800)
    units[joint] = dict(type="hinge", points=[left[1]], rotation=[0,0,1])
    rig[bone] = dict(parent=parent, joint=joint)
    parent = bone
    for k, side in enumerate(["far","palm","near","back"]):
        j = (k+1)%4
        ids = []
        for inside, outside in [(left,outer[i]),(right,outer[i+1])]:
            ids.extend([inside[k],outside[k],outside[j],inside[j]])
        tissue(side+str(i),bone,ids,[1,2,6,5])
tissue("tip",parent,right+outer[3],[4,5,6,7])
units["stop"] = dict(type="rigidHex", density=1200,
                     points=ring("stopL",50,46,54,10)+ring("stopR",94,46,54,10))
model = dict(format="BFS-Units/1", points=points, units=units, rig=rig)
(root/"finger_shell.bfsu").write_text(json.dumps(model,indent=2)+"\n")
with (root/"finger_shell.jsonl").open("w") as out:
    print(json.dumps(dict(op="load", revision=0, file="finger_shell.bfsu")),file=out)
    for i in range(41):
        flex = .5-.5*math.cos(math.pi*min(i,40-i,16)/16)
        controls = {k:dict(deg=a*flex) for k,a in zip(joints,[15,25,15])}
        print(json.dumps(dict(op="step",revision=1,dt=1/60,controls=controls)),file=out)
