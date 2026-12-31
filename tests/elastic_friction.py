"""Press and slide an independent soft pad beneath another pad."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'elastic_friction.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, reply = map(json.loads, out.splitlines())
assert created['ok'] and reply['ok'], out[:500]
frames = reply['result']['frames']
hits = [c for f in frames for c in f['contacts']]
assert hits and hits[0]['frictionOnBN'][0] > 0
for c in hits:
    force, slip = c['frictionOnBN'], c['slipMps']
    assert abs(sum(x*y for x,y in zip(force,c['normal']))) < 1e-10
    assert math.hypot(*force) <= .3*2*c['depthMM'] + 1e-10
    assert sum(x*y for x,y in zip(force,slip)) <= 0
    assert math.dist(c['forceOnAN'], [-x for x in c['forceOnBN']]) < 1e-10
assert any(f['points']['q'][0] > 0 for f in frames)
print(max(math.hypot(*c['frictionOnBN']) for c in hits),max(f['points']['q'][0] for f in frames))
