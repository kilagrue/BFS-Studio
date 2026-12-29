import json
import math
from pathlib import Path
import subprocess
import sys

model = json.loads(Path(sys.argv[2]).read_text())


def run(*requests):
    commands = [dict(op="create", revision=0, model=model), *requests]
    result = subprocess.check_output([sys.argv[1]], text=True,
        input="".join(json.dumps(cmd)+"\n" for cmd in commands))
    rows = list(map(json.loads, result.splitlines()))
    assert len(rows) == len(commands)
    return rows


def deform(level):
    return dict(op="deform", controls={}, activation={"fan": level})


def step(level):
    return dict(deform(level), op="step", revision=1, dt=1/60)


rows = run(deform(0), deform(.5), deform(1),
           dict(deform(1), controls={"slide":{"mm":-2}}))
rest, half, full, moved = [r["result"] for r in rows[1:]]
for f in (rest, half, full, moved):
    assert f["converged"]
    assert f["points"]["a"] == [0,0,0]
    for name in ("upper","lower"):
        assert abs(f["flesh"][name]["volumeMM3"]-100)<.001
        assert math.isclose(f["fiberStrain"][name],
                            math.dist(f["points"]["c"],f["points"]["e"])/12-1,
                            abs_tol=1e-5)
assert full["targetStrain"] == {"upper":-.25,"lower":-.25}
assert full["fiberStrain"]["upper"] < half["fiberStrain"]["upper"] < -.05
assert full["points"]["b"] == [20,0,0] and full["points"]["d"][2]>6
assert moved["points"]["b"] == [18,0,0] and moved["points"]["d"][0]==9
bad = [step(-1),step(1.01),step(True),dict(step(0),activation={"typo":1}),
       dict(step(0),activation=[])]
rows = run(step(1), *bad, step(.5), *[step(0) for _ in range(60)])
assert all(not r["ok"] for r in rows[2:2+len(bad)])
assert rows[2+len(bad)] == run(step(1),step(.5))[-1]
assert rows[1]["result"]["fiberStrain"]["upper"] < -.05
assert abs(rows[-1]["result"]["fiberStrain"]["upper"])<.001
model["units"]["lower"]["fiber"]["bundle"]="other"
split = run(deform(1))[-1]["result"]
assert split["targetStrain"] == {"lower":0,"upper":-.25}
# The shared apex couples actual strains through volume conservation.
assert full["fiberStrain"]["upper"] < split["fiberStrain"]["upper"] < 0
model["units"]["lower"]["fiber"]["axis"]=[0,0,1]
independent=run(deform(1))[-1]["result"]
assert independent["fiberStrain"]["upper"] < 0 < independent["fiberStrain"]["lower"]
for other in ("origin","slide","unknown"):
    model["units"]["upper"]["secondBone"]=other
    assert not run()[0]["ok"]
