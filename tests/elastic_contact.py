"""Two independent pads separated by 0.05 mm. Only the lower pad is loaded."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'elastic_contact.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, reply = map(json.loads, out.splitlines())
assert created['ok'] and reply['ok'], out[:500]
frames = reply['result']['frames']
assert not frames[0]['contacts']
hits = [f for f in frames if f['contacts']]
assert hits
for f in hits:
    c, = f['contacts']
    assert c['a']=='pad' and c['b']=='top'
    assert c['forceOnBN'][2] > 0
    assert math.dist(c['forceOnAN'], [-x for x in c['forceOnBN']]) < 1e-10
    assert math.isclose(math.hypot(*c['forceOnBN']),2*c['depthMM'])
assert any(f['volumeRatios']['top'] < .9999 and
           sum(f['reactionN'][k][2] for k in 'mnop') < 0 for f in hits)
print(max(f['peakDepthMM'] for f in frames),min(f['volumeRatios']['top'] for f in frames))
