"""Twelve-point sleeve and tapered end using only attached soft hexes."""
import json
from pathlib import Path

root = Path(__file__).resolve().parent
model = json.loads((root / "finger_taper.bfsu").read_text())
units = model["units"] = {k:v for k,v in model["units"].items()
                          if v["type"] in ("hinge","rigidHex")}
points = model["points"] = {k:model["points"][k] for v in units.values() for k in v["points"]}
profile = [(-9.6,-3),(-8.2,-5.7),(-6,-7),
           (-.6,-7),(3,-5.7),(5,-3),
           (5,3),(3,5.7),(-.6,7),
           (-6,7),(-8.2,5.7),(-9.6,3)]


def ring(prefix,x,coords,scale=1):
    ids = []
    for k,(y,z) in enumerate(coords):
        key = f"{prefix}_{k}"
        points[key] = [x, (y+2.5)*scale-2.5, z*scale]
        ids.append(key)
    return ids


def tiles(core, rim):
    for i in range(4):
        k = 3*i
        j = (i+1)%4
        yield [core[i], *rim[k:k+3]]
        yield [core[i], rim[k+2], rim[3*j], core[j]]


def hexcell(name,host,ids,under=None):
    units[name] = dict(type="softHex", bone=host, points=ids, density=1050,
                       material=dict(frequencyHz=14,dampingRatio=.8))
    if under:
        units[name]["under"] = under


def skin(name, cell, indices):
    ids = units[cell]["points"]
    units[name] = dict(type="quad",flesh=cell,points=[ids[i] for i in indices])


rings = [ring(f"rim{i}",x,profile) for i,x in enumerate([0,42,67,82])]
rings.append(ring("rim4",89.3,profile,.65))
tip = ring("cap",89.3,[(-7,-4),(0,-4),(0,4),(-7,4)],.65)
for i in range(4):
    host = f"bone{min(i,2)}"
    ids = units[host]["points"]
    left,right = (ids[:4],ids[4:]) if i<3 else (ids[4:],tip)
    for k,(a,b) in enumerate(zip(tiles(left,rings[i]),tiles(right,rings[i+1]))):
        cell = f"band{i}_{k}"
        hexcell(cell,host,a+b,f"band2_{k}" if i==3 else None)
        for edge in range(1,2 if k%2 else 3):
            j = 3*(k//2) + (2 if k%2 else edge-1)
            skin(f"surface{i}_{j}",cell,[edge,edge+1,edge+5,edge+4])
        if i==3:
            skin(f"end_{k}",cell,[4,5,6,7])
hexcell("tip","bone2",units["bone2"]["points"][4:]+tip)
skin("skin_tip","tip",[4,5,6,7])
(root/"finger_oval.bfsu").write_text(json.dumps(model,indent=2)+"\n")
motion=(root/"finger_taper.jsonl").read_text()
(root/"finger_oval.jsonl").write_text(motion.replace("finger_taper.bfsu","finger_oval.bfsu"))

# Material coordinates remain fixed to the skin vertices in the rest pose.
nail = {}
for i in (2,3):
    for j in (10,11,0):
        face = f"surface{i}_{j}"
        nail[face] = [[(points[k][0]-79.8)/7.5, points[k][2]/4.6]
                      for k in units[face]["points"]]
appearance = dict(rollDeg=-48, nailUV=nail,
                  cutFaces=[f"surface{i}_{j}" for i in range(4) for j in (7,8,9)])
(root/"finger_oval.skin.json").write_text(json.dumps(appearance,indent=2)+"\n")
