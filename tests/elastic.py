"""One 10 mm right tetrahedron stretched 10% along X, zero Poisson ratio."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'elastic.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, reply = map(json.loads, out.splitlines())
assert created['ok'] and reply['ok'], out
r = reply['result']
assert math.isclose(r['volumeRatio'], 1.1)
assert math.isclose(r['greenStrain'][0][0], .105)
assert math.isclose(r['cauchyPa'][0][0], 1050/1.1)
assert math.isclose(r['energyJ'], 5000*(.105-math.log(1.1))/6e6)
forces = r['internalForcesN']
assert math.dist(forces['b'], [-(1050/1.1)*1e-4/6,0,0]) < 1e-9
assert math.dist(list(map(sum,zip(*forces.values()))), [0,0,0]) < 1e-9
