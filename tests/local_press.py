"""A moving arm compresses a soft pad on a fixed support."""
import json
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

assert not run(dict(frames[0], passiveContact=False))[0]["ok"]
assert not run(dict(frames[0], localContact=1))[0]["ok"]
rows = run(*frames)
assert len(rows) == 80
for r in rows:
    assert r["ok"], r
    f = r["result"]
    assert f["converged"] and not f["rigidEvents"]
    assert f["passiveContact"]["removedKineticJ"] >= 0
chains = [r["result"]["chain"] for r in rows]
for c in chains[29:60]:
    near, far = (c["joints"][k] for k in ("socket","bend"))
    assert near["brakedSteps"] == c["jointSteps"]
    assert abs(near["speedRadS"]) < 1e-6
    assert far["brakedSteps"] == 0 and far["speedRadS"] > .3
assert chains[59]["controls"]["bend"]["deg"] - chains[29]["controls"]["bend"]["deg"] > 5
assert all(j["speedRadS"] < 0 and j["brakedSteps"] == 0
           for j in chains[-1]["joints"].values())
