"""Two hinges load and release a soft pad. Check energy from world positions."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
model = json.loads(demo.with_suffix(".bfsu").read_text())
rows = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                               input=demo.read_text(), text=True).splitlines()
assert len(rows) == 97
frames = []
for line in rows[1:]:
    reply = json.loads(line)
    assert reply["ok"], reply
    r = reply["result"]
    assert r["converged"] and not r["rigidEvents"]
    assert r["passiveContact"]["removedKineticJ"] >= 0
    # 70 x 24 x 50 mm pad, eight equal node masses, four free corners.
    mass = 70 * 24 * 50 * 1e-9 * 1050 / 8
    displacement2 = sum(math.dist(model["points"][k], r["points"][k]) ** 2
                        for k in ("s0", "s1", "s4", "s5"))
    energy = .5 * mass * (2 * math.pi * 6) ** 2 * displacement2 * 1e-6
    assert math.isclose(energy, r["fleshSpringJ"], rel_tol=1e-4, abs_tol=1e-10)
    frames.append(r)
assert frames[59]["fleshSpringJ"] > 1e-4
assert frames[-1]["fleshSpringJ"] < frames[59]["fleshSpringJ"] * .001
for key in ("socket", "bend"):
    joints = [r["chain"]["joints"][key] for r in frames]
    assert joints[9]["speedRadS"] > 0
    assert all(abs(j["speedRadS"]) < .001 and j["fleshImpulseNms"] < 0
               for j in joints[29:60])
    assert joints[60]["speedRadS"] < 0
