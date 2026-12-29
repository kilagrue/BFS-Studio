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


names = ["shoulder","elbow","wrist"]
rows = run(*frames)
for i,row in enumerate(rows):
    assert row["ok"],row
    r=row["result"]
    c=r["chain"]
    assert abs(r["timeS"]-(i+1)/60)<1e-8 and r["converged"]
    w=energy=0
    for j,name in enumerate(names):
        assert abs(c["controls"][name]["deg"])<=40
        w+=c["joints"][name]["speedRadS"]
        energy+=.5*w*w*frames[i]["joints"][name]["inertiaKgM2"]
        length=math.dist(r["points"][str(j+1)],r["points"][str(j+2)])
        assert abs(length-[180,160,80][j])<.0002
    assert math.isclose(energy,c["kineticJ"],abs_tol=1e-10)

# At rest a wrist-only load produces opposite relative motion at the elbow.
h=1/240
spec={j:dict(v,dampingNmsPerRad=0) for j,v in frames[0]["joints"].items()}
spec["wrist"]["loadNm"]=1
probe=dict(frames[0],dt=h,joints=spec,activation={})
chain=run(probe)[0]["result"]["chain"]
for key,w in zip(names,[0,-h/.055,h/.055+h/.015]):
    assert abs(chain["joints"][key]["speedRadS"]-w)<1e-8
reach=dict(frames[0],dt=h,activation={"reachP":1})
c=run(reach)[0]["result"]["chain"]
torques=c["lastStepForces"]["reachP"]["torqueNm"]
assert set(torques)=={"elbow","shoulder"}
assert all(abs(x-.45*275*.18*.025)<1e-6 for x in torques.values())
limited=dict(probe,joints=dict(spec,wrist=dict(spec["wrist"],maxDeg=.01)))
c=run(limited)[0]["result"]["chain"]
assert abs(c["controls"]["wrist"]["deg"]-.01)<1e-8
assert c["joints"]["wrist"]["limitImpulseNms"]<0
bad=[dict(reach,activation={"missing":1}),dict(reach,revision=0),
     dict(probe,joints=dict(spec,wrist=dict(spec["wrist"],loadNm=10000)))]
seq=run(reach,*bad,reach,dict(op="resetMotion",revision=1),reach)
assert all(not r["ok"] for r in seq[1:-3])
assert seq[-3]==run(reach,reach)[1] and seq[0]==seq[-1]
