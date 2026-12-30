"""Extend the V23 sleeve with two successively narrower soft-hex layers."""
import json
from pathlib import Path

root = Path(__file__).resolve().parent
model = json.loads((root / "finger_shell.bfsu").read_text())
points, units = model["points"], model["units"]
# Move the last two sections back to make room for the rounded end.
for i in range(4):
    points[f"end2_{i}"][0] = 82
    points[f"outer3_{i}"][0] = 85
del units["skin_tip"]
host = "tip"
for name, x, back, palm, width in [
    ("shoulder", 88, -8.7, 4, 5.8),
    ("crown", 90, -6, 1.8, 3.5),
]:
    ring = [f"{name}_{i}" for i in range(4)]
    for key, (y,z) in zip(ring, [(back,-width),(palm,-width),(palm,width),(back,width)]):
        points[key] = [x,y,z]
    ids = units[host]["points"][4:] + ring
    units[name] = dict(type="softHex", bone="bone2", under=host, points=ids,
                       material=units[host]["material"], density=1050)
    for i, side in enumerate(("far","palm","near","back")):
        j = (i+1)%4
        units[f"skin_{side}_{name}"] = dict(type="quad", flesh=name,
                                             points=[ids[k] for k in (i,j,j+4,i+4)])
    host = name
units["skin_tip"] = dict(type="quad", flesh=host, points=ring)
(root/"finger_taper.bfsu").write_text(json.dumps(model,indent=2)+"\n")
commands = (root/"finger_shell.jsonl").read_text().splitlines()
with (root/"finger_taper.jsonl").open("w") as out:
    for line in commands:
        cmd = json.loads(line)
        if cmd["op"] == "load":
            cmd["file"] = "finger_taper.bfsu"
        else:
            cmd["contactToleranceMM"] = 0.00002
        print(json.dumps(cmd), file=out)
