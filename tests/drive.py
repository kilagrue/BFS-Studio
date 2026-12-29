import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, *frames = map(json.loads, demo.read_text().splitlines())


def run(requests):
    data = ''.join(json.dumps(r)+'\n' for r in [load]+requests)
    lines = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                                    input=data, text=True).splitlines()
    assert len(lines)==len(requests)+1
    return list(map(json.loads,lines[1:]))


def angle(d):
    return d["drive"]["controls"]["elbow"]["deg"]


results = [row["result"] for row in run(frames)]
angles = [angle(r) for r in results]
assert len(angles)==240 and 39<max(angles)<43 and -43<min(angles)<-39
assert angles.index(max(angles))>44 and abs(angles[-1])<.1
for i,r in enumerate(results):
    assert r["converged"] and abs(r["timeS"]-(i+1)/60)<1e-9
    assert abs(math.dist(r["points"]["pivot"],r["points"]["wrist"])-230)<1e-4
    d=r["drive"]
    assert d["jointSteps"]==4 and not d["hitLimit"]
    assert math.isclose(d["kineticJ"], .5*frames[i]["inertiaKgM2"]*d["speedRadS"]**2)
    for name,force in d["muscles"].items():
        assert abs(r["fiberStrain"][name]-(force["lengthMM"]/180-1))<1e-5

slow=run([dict(r,dt=1/30) for r in frames[1::2]])
assert max(abs(angle(row["result"])-a) for row,a in zip(slow,angles[1::2]))<.1
flex=dict(frames[44],maxDeg=3)
extend=dict(frames[134],maxDeg=3)
limited = run([flex]*15+[extend]*3)
stop=limited[14]["result"]
assert angle(stop)==3 and stop["drive"]["speedRadS"]==0
assert stop["drive"]["limitImpulseNms"]<0 and stop["drive"]["hitLimit"]
assert angle(limited[-1]["result"])<3

bad=[dict(flex,inertiaKgM2=0),dict(flex,loadNm=1e6),dict(flex,revision=0),
     dict(flex,activation={"bad":1}),dict(op="step",dt=.01,controls={},revision=1)]
trial=run([flex,*bad,flex,dict(op="resetMotion",revision=1),flex])
assert all(not r["ok"] for r in trial[1:1+len(bad)])
assert trial[-3]==limited[1] and trial[-1]==limited[0]
# With no tension or drag, a constant load gives a known velocity.
probe=dict(frames[0],activation={},dt=1/240,loadNm=.5,dampingNmsPerRad=0)
speed=run([probe])[0]["result"]["drive"]["speedRadS"]
assert math.isclose(speed,.5/240/probe["inertiaKgM2"])
