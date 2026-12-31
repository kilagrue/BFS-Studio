"""One obliquely loaded pair of independent pads."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'static_friction.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, reply = map(json.loads, out.splitlines())
assert created['ok'] and reply['ok'], out[:500]
hits = [c for f in reply['result']['frames'] for c in f['contacts']]
states = [c['frictionState'] for c in hits]
print(states.count('stick'), states.count('slide'))
assert 'stick' in states and 'slide' in states
for c in hits:
    friction = c['frictionOnBN']
    normal = 2*c['depthMM']
    assert math.hypot(*friction) <= .65*normal + 1e-10
    if c['frictionState']=='slide':
        assert math.isclose(math.hypot(*friction),.3*normal)
    assert sum(x*y for x,y in zip(friction,c['trialSlipMps'])) <= 0
# The contact normal can change between substeps. Require measured slip below 0.001 mm/s.
assert any(c['frictionState']=='stick' and math.hypot(*c['slipMps'])<1e-6
           and math.hypot(*c['frictionOnBN'])>1e-6 for c in hits)
