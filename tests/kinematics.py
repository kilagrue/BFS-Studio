"""Exercise absolute poses through the public JSONL interface."""
import json
import math
from pathlib import Path
import subprocess
import sys

model = json.loads(Path(sys.argv[2]).read_text())


def pose(angle, order="AB"):
    return dict(op="pose", controls=dict(slide=dict(mm=5), elbow=dict(deg=angle),
                socket=dict(degA=angle, degB=angle, order=order)))


bad = [
    pose(90, "AA"),
    dict(op="pose", controls={"bar": {"deg": 1}}),
    dict(op="pose", controls={"slide": {"mm": "5"}}),
    dict(op="patch", revision=1, changes={"rig": {"car": {"parent": "tool", "joint": "slide"}}}),
    dict(op="patch", revision=1, changes={"units": {
        "socket": dict(model["units"]["socket"], rotationB=[-1, 0, 0])}}),
]
requests = [dict(op="create", revision=0, model=model), *bad,
            pose(90), pose(90, "BA"), *[pose(i) for i in range(-180, 181)],
            pose(90), dict(op="pose", controls={}), dict(op="export")]
output = subprocess.check_output([sys.argv[1]], text=True,
                                 input="".join(json.dumps(r)+"\n" for r in requests))
responses = list(map(json.loads, output.splitlines()))
assert len(responses) == len(requests)
for i, reply in enumerate(responses):
    assert reply["revision"] == 1 and reply["ok"] == (i == 0 or i > len(bad)), reply
assert responses[-1]["result"]["model"] == model
poses = [r["result"] for r in responses[len(bad)+1:-1]]
assert poses[-1]["points"] == model["points"]
assert poses[0] == poses[-2]
assert math.dist(poses[0]["points"]["tip"], [25, 52, 10]) < 1e-4
assert math.dist(poses[0]["points"]["tz"], [41, 52, 10]) < 1e-4
assert math.dist(poses[1]["points"]["tz"], [25, 68, 10]) < 1e-4
for p in poses:
    assert p["maxErrorMM"] < 1e-4
    assert math.isclose(p["rigidMassKg"], 0.0055488)
    for name, frame in p["frames"].items():
        for point in model["units"][name]["points"]:
            v = model["points"][point] + [1]
            mapped = [sum(x*y for x, y in zip(row, v)) for row in frame["matrix"]]
            assert math.dist(mapped, p["points"][point]+[1]) < 1e-4
print("max distance error in mm", max(p["maxErrorMM"] for p in poses))
