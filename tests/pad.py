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


def simulate(commands):
    rows = run(*commands)
    assert all(r["ok"] for r in rows), rows[-1]
    return [r["result"] for r in rows]


on = simulate(frames)
off = simulate([dict(f, fleshFeedback=False) for f in frames])
for i, (a,b) in enumerate(zip(on,off)):
    j = a["chain"]["joints"]["socket"]
    ref = b["chain"]["joints"]["socket"]
    assert "fleshImpulseNms" not in ref
    assert not a["rigidEvents"] and not b["rigidEvents"]
    if j["fleshImpulseNms"]:
        assert i > 0 and a["boneContactSteps"] > 0
        assert j["fleshImpulseNms"] < 0 and j["speedRadS"] < ref["speedRadS"]
        break
    assert j["speedRadS"] == ref["speedRadS"]
else:
    raise AssertionError("missing reaction")
assert on[-1]["chain"]["controls"]["socket"]["deg"] < off[-1]["chain"]["controls"]["socket"]["deg"]
assert not run(dict(frames[0], fleshFeedback=1))[0]["ok"]
