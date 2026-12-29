import json
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, *steps = map(json.loads, demo.read_text().splitlines())
exe = Path(sys.argv[1]).resolve()


def run(requests):
    data = ''.join(json.dumps(r)+'\n' for r in [load]+requests)
    out = subprocess.check_output([exe], cwd=demo.parent, text=True, input=data)
    loaded, *rows = map(json.loads, out.splitlines())
    assert loaded["ok"] and len(rows) == len(requests)
    return rows


rows = run(steps)
frames = [r["result"] for r in rows]
assert all(f["converged"] and f["peakResidualMM"] <= 1e-4 for f in frames)
assert frames[3]["contactSteps"] > 0
assert all(abs(f["timeS"]-(i+1)/60)<1e-9 for i,f in enumerate(frames))
x = [f["points"]["p20"][0] for f in frames]
assert min(x)<-1 and max(x[10:])>0.1 and abs(x[-1])<0.001
assert frames[-1]["maxSpeedMMs"]<0.02
damped = run([dict(s, dampingRatio=1.2) for s in steps[:15]])
assert max(r["result"]["points"]["p20"][0] for r in damped[10:])<0.1
first = steps[0]
bad = [dict(first, dt=0), dict(first, revision=0), dict(first, frequencyHz=-1),
       dict(first, controls={"slide":{"mm":-2000}})]
attempt = run([first,*bad,steps[1],dict(op="resetMotion",revision=1),first])
assert all(not r["ok"] for r in attempt[1:5])
assert attempt[5] == rows[1] and attempt[-1] == rows[0]
fast = run([dict(first,dt=0.001,controls={"slide":{"mm":-9}})])[0]
assert fast["result"]["substeps"] >= 5
