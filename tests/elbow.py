import json
import math
from pathlib import Path
import subprocess
import sys

model = json.loads(Path(sys.argv[2]).read_text())
_, rest, flex, extend, both = map(json.loads, Path(sys.argv[2]).with_suffix('.jsonl').read_text().splitlines())


def run(*requests):
    commands = [dict(op="create", revision=0, model=model), *requests]
    data = "".join(json.dumps(c)+"\n" for c in commands)
    rows = subprocess.check_output([sys.argv[1]], text=True, input=data).splitlines()
    assert len(rows)==len(commands)
    return list(map(json.loads,rows))[1:]


cases = [rest, flex, extend, both, dict(flex, maxDeg=10), dict(flex,loadNm=-.5)]
rows = run(*cases, dict(op="export"))
assert rows[-1]["result"]["model"] == model
angles=[]
for req,row in zip(cases, rows):
    assert row['revision']==1 and row['ok'] and row['result']['converged'], row
    d=row['result']
    b=d['balance']
    angle=b['controls']['elbow']['deg']
    angles.append(angle)
    pts=d['points']
    assert abs(math.dist(pts['pivot'],pts['wrist'])-230)<1e-4
    net=req.get('loadNm',0)-math.radians(angle)*req['springNmPerRad']
    for name,path in b['muscles'].items():
        a,p=pts[name+'A'],pts[name+'B']
        length=math.dist(a,p)
        assert abs(length-path['lengthMM'])<1e-4
        assert abs(d['fiberStrain'][name]-(length/180-1))<1e-5
        force=max(0,length-180*(1-.2*req['activation'][name]))*2
        torque=(p[0]*a[1]-p[1]*a[0])*force/length/1000
        assert abs(path['torqueNm']-torque)<1e-5
        net+=torque
    assert abs(net+b['reactionNm'])<1e-5
assert angles[0]==angles[3]==0 and 0<angles[5]<angles[1]
assert abs(angles[1]+angles[2])<1e-4
assert angles[4]==10 and rows[4]['result']['balance']['atLimit']
assert all(p['tensionN']==72 for p in rows[3]['result']['balance']['muscles'].values())
invalid=[dict(flex,hinge="forearm"),dict(flex,activation={"bad":1}),
         dict(flex,minDeg=10),dict(flex,stiffnessNPerMM={"biceps":-1}),
         dict(flex,controls={"elbow":{"deg":12}}),dict(flex,activation={"biceps":1.1})]
assert all(not r["ok"] for r in run(*invalid))
model['units']['biceps']['fiber']['axis']=[0,1,0]
assert not run(flex)[0]['ok']
