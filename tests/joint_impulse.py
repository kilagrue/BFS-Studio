"""One cube hinged at corner a. Izz about the pin is 1/150 kg m²."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'joint_impulse.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, reply = map(json.loads, out.splitlines())
assert created['ok'] and reply['ok'], out
r = reply['result']
assert math.dist(r['deltaOmegaRadS'], [0,0,15]) < 1e-5
assert math.dist(r['deltaVelocityMps'], [-.75,.75,0]) < 1e-6
assert math.dist(r['reactionNs'], [-.75,-.25,-1]) < 1e-6
assert math.dist(r['reactionCoupleNms'], [-.0375,.0625,0]) < 1e-6
assert math.isclose(r['kineticFromRestJ'], .75, abs_tol=1e-6)
