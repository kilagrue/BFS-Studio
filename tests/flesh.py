import json
import math
from pathlib import Path
import subprocess
import sys

model = json.loads(Path(sys.argv[2]).read_text())


def solve():
    requests = [dict(op="create", revision=0, model=model)]
    requests += [dict(op="deform", controls={"slide": {"mm": d}})
                 for d in (0, 1, 4, 0)]
    out = subprocess.check_output([sys.argv[1]], text=True,
                                  input="".join(json.dumps(r)+"\n" for r in requests))
    replies = list(map(json.loads, out.splitlines()))
    assert all(r["ok"] and r["revision"] == 1 for r in replies), replies
    rest, gap, hit, released = [r["result"] for r in replies[1:]]
    assert rest == released and gap["initialContacts"] == 0
    assert hit["initialContacts"] == 1
    assert hit["converged"] and hit["penetrationMM"] < 1e-4, hit
    for name, cell in hit["flesh"].items():
        assert cell["massKg"] == rest["flesh"][name]["massKg"]
        assert cell["relativeError"] < 1e-4
    assert hit["points"]["p40"] == [0, 0, 18]
    return hit["points"]


p = solve()
for k in range(4):
    for i in (2, 3):
        assert math.isclose(p[f"p{i}{k}"][2], 9, abs_tol=1e-4)
assert p["p20"][0] < -1 and p["p30"][0] < -1
model["units"]["lower"].update(type="softTet", points=["p10","p11","p13","p20"])
p = solve()
# With a pinned base and constant volume, the tetrahedron keeps its height.
assert math.isclose(p["p20"][2], 10, abs_tol=1e-4)
assert p["p30"][0] > 0 and p["p30"][2] > 8
