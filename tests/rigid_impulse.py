"""One 1 kg cube, 50 mm moment arm, 1 N s tangential impulse."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'impulse.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, response = map(json.loads, out.splitlines())
assert created['ok'] and response['ok'], out
r = response['result']
assert math.dist(r['deltaVelocityMps'], [0, 1, 0]) < 1e-6
assert math.dist(r['deltaOmegaRadS'], [0, 0, 30]) < 1e-5
assert math.isclose(r['kineticFromRestJ'], 1.25, abs_tol=1e-6)
