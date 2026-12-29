"""Independent gravity, inertia and world-axis checks for driveChain."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, *frames = map(json.loads, demo.read_text().splitlines())


def run(*commands):
    data = "".join(json.dumps(c)+"\n" for c in [load, *commands])
    rows = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                                   input=data, text=True).splitlines()
    assert len(rows) == len(commands)+1
    return list(map(json.loads, rows[1:]))


# One elbow rotor and a point load at a 0.2 m radius.
h = 1/240
spec = dict(frames[0]["joints"]["elbow"], inertiaKgM2=.03,
            payload=dict(massKg=2, centerMM=[380,0,0]), dampingNmsPerRad=0,
            springNmPerRad=0)
probe = dict(frames[0], dt=h, joints={"elbow":spec}, activation={},
             stiffnessNPerMM={})
bad = [dict(probe,gravityMps2=[0,1]),dict(probe,gravityMps2=[0,0,"x"]),
       dict(probe,joints={"elbow":dict(spec,payload=dict(massKg=-1,centerMM=[1,2,3]))})]
results = run(*bad,probe)
assert all(not r["ok"] for r in results[:-1])
c = results[-1]["result"]["chain"]
j = c["joints"]["elbow"]
assert abs(j["gravityNm"] + 3.924)<1e-6
assert abs(c["massMatrixKgM2"]["elbow"]["elbow"]-.11)<1e-7
assert abs(j["speedRadS"]+3.924*h/.11)<1e-6

names = ["shoulder","elbow","wrist"]
rows = run(*frames)
zs = []
for row in rows:
    assert row["ok"],row
    r = row["result"]
    c = r["chain"]
    assert r["converged"] and r["maxErrorMM"]<.0002
    zs.append(r["points"]["4"][2])
    M = c["massMatrixKgM2"]
    w = {k:c["joints"][k]["speedRadS"] for k in names}
    assert all(M[a][b]==M[b][a] for a in names for b in names)
    energy = sum(.5*w[a]*M[a][b]*w[b] for a in names for b in names)
    assert abs(energy-c["kineticJ"])<1e-9 and energy>=0
assert max(zs)-min(zs)>100

# Differentiate a cable's length using independent FK at a bent posture.
before = rows[44]["result"]["chain"]["controls"]
one = dict(frames[45],dt=h)
commands = []
for k in names[:2]:
    for sign in (-1,1):
        offset = before[k]["deg"]+sign*.1
        commands.append(dict(op="pose",controls=dict(before,**{k:{"deg":offset}})))
out = run(*frames[:45],*commands,one)
def length(row):
    p = row["result"]["points"]
    return math.dist(p["reachPA"],p["reachPB"])
force = out[-1]["result"]["chain"]["lastStepForces"]["reachP"]
assert force["tensionN"]>0
for i,k in enumerate(names[:2]):
    derivative=(length(out[46+2*i])-length(out[45+2*i]))/math.radians(.2)
    assert abs(force["torqueNm"][k]+.001*force["tensionN"]*derivative)<.001
