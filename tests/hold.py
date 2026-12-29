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

assert not run(dict(frames[0], fleshFeedback=False))[0]["ok"]
assert not run(dict(frames[0], passiveContact=1))[0]["ok"]
rows = run(*frames)
assert len(rows) == 144
for row in rows:
    assert row["ok"], row
    r = row["result"]
    assert r["converged"] and not r["rigidEvents"]
    assert r["passiveContact"]["removedKineticJ"] >= 0
    assert r["peakResidualMM"] < .001
chains = [row["result"]["chain"] for row in rows]
angles = [c["controls"]["socket"]["deg"] for c in chains]
rates = [c["joints"]["socket"]["speedRadS"] for c in chains]
assert 5.7 < angles[119] < 7
assert max(angles[60:120]) - min(angles[60:120]) < .001
assert max(map(abs,rates[60:120])) < .001
assert rates[120] < 0 and angles[120] < angles[119]
assert angles[-1] < 0
assert all(c["joints"]["socket"]["fleshImpulseNms"] <= 0 for c in chains[:120])
assert rows[-1]["result"]["passiveContact"]["probeCount"] == 0
