import json
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, grow, press, export = map(json.loads, demo.read_text().splitlines())
faces = dict(op="attachments")


def run(*commands):
    data = "".join(json.dumps(c)+"\n" for c in commands)
    rows = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                                   input=data, text=True).splitlines()
    assert len(rows) == len(commands)
    return list(map(json.loads, rows))


invalid = [
    dict(grow, revision=0), dict(grow, heightMM=-1),
    dict(grow, profile={"p001": 4}), dict(grow, profile={"missing": 2}),
    dict(grow, faces=[dict(bone="base0", face=3)], profile={}),
    dict(grow, faces=grow["faces"]*2), dict(grow, density=-1),
    dict(grow, material={"frequencyHz": 2})
]
rows = run(load, faces, *invalid, grow, faces, press, export,
           dict(grow, revision=2), dict(grow, revision=2, prefix="second"), export)
assert all(not r["ok"] and r["revision"] == 1 for r in rows[2:-7])
built, remaining, contact, saved, duplicate, occupied, final = rows[-7:]
assert built["revision"] == 2 and built["result"]["generated"]["newPoints"] == 18
assert len(rows[1]["result"]["faces"]) == len(remaining["result"]["faces"])+8
assert not duplicate["ok"] and not occupied["ok"] and saved == final
assert contact["result"]["converged"]
assert contact["result"]["boneContacts"][0]["flesh"] == "bundle.c3"
model = saved["result"]["model"]
cells = [model["units"][k] for k in built["result"]["generated"]["units"]]
assert len(cells) == 8 and all(c["material"] == grow["material"] for c in cells)
for a,b in zip(cells,cells[1:]):
    assert len(set(a["points"]) & set(b["points"])) == 4
assert run(dict(op="create",revision=0,model=model),press)[1]["result"] == contact["result"]

tet = dict(format="BFS-Units/1", points=dict(a=[0,0,0],b=[3,0,0],c=[0,3,0],d=[0,0,3]),
           units=dict(root=dict(type="rigidTet",points=list("abcd"),density=1800)))
cmd = dict(grow,faces=[dict(bone="root",face=0)],profile={})
result = run(dict(op="create",model=tet,revision=0),cmd,export)[2]["result"]["model"]
assert result["units"]["bundle.c0"]["type"] == "softTet"
assert result["points"]["bundle.p0"] == [1,1,-10]
