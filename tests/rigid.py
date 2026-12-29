"""A hinged cuboid meets a stationary stop at an analytically known angle."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, *frames = map(json.loads, demo.read_text().splitlines())


def run(*commands):
    payload = ''.join(json.dumps(r)+'\n' for r in (load,*commands))
    rows = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                                   input=payload, text=True).splitlines()
    assert len(rows) == len(commands)+1
    return list(map(json.loads,rows[1:]))


def probe(angle):
    return dict(op="rigidContacts",controls={"socket":{"deg":angle}})


def angle(r):
    return r["chain"]["controls"]["socket"]["deg"]


expected = math.degrees(math.asin(70/math.hypot(160,30))-math.atan2(30,160))
before,after=run(probe(expected-.01),probe(expected+.01))
assert not before["result"]["contacts"]
hit=after["result"]["contacts"][0]
assert (hit["a"],hit["b"])==("arm","stop")
assert hit["normal"]==[0,1,0] and .02<hit["depthMM"]<.03
rows=run(*frames)
data=[r["result"] for r in rows]
assert all(r["converged"] and r["points"]["c"][1]<=70.00011 for r in data)
assert abs(max(map(angle,data))-expected)<.0001
held=data[20:60]
for r in held:
    assert abs(r["chain"]["joints"]["socket"]["speedRadS"])<1e-8
    assert abs(angle(r)-expected)<.0001
    assert r["maxErrorMM"]<.0002
    for e in r["rigidEvents"]:
        assert e["normalImpulseNs"]>0
        assert math.dist(e["pointMM"],[math.sqrt(160**2+30**2-70**2),70,20])<.002
assert angle(data[60])<angle(held[-1]) and not data[60]["rigidEvents"]
assert not run(probe(angle(held[-1])))[0]["result"]["contacts"]
# Turning protection back on from an overlapping state must reject atomically.
off=[dict(r,rigidCollision=False) for r in frames[:16]]
trial=run(*off,frames[16],off[-1])
assert angle(trial[-3]["result"])>expected and not trial[-2]["ok"]
assert trial[-1]==run(*off,off[-1])[-1]
# Tetrahedron probe with the same hinge and fixed stop.
model=json.loads(demo.with_suffix(".bfsu").read_text())
model["units"]["arm"].update(type="rigidTet",points=list("abch"))
created,overlap=run(dict(op="create",revision=1,model=model),probe(20))
assert created["ok"] and overlap["result"]["contacts"][0]["depthMM"]>0
