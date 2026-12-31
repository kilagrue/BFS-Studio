"""Two-axis rotation about the corner of a single cube."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'ball_flight.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, reply = map(json.loads, out.splitlines())
assert created['ok'] and reply['ok'], out
frames = reply['result']['frames']
assert len(frames) == 2
for f in frames:
    a, b = f['angleRad']
    assert a > 0 and b < 0
    assert f['points']['a'] == [0,0,0]
    # AB applies Z first, then Y.
    edge = [100*math.cos(a)*math.cos(b), 100*math.sin(a),
            -100*math.cos(a)*math.sin(b)]
    assert math.dist(f['points']['b'], edge) < 1e-6
    x,y,z = f['reactionCoupleNm']
    assert abs(y) < 1e-8 and abs(x*math.sin(b)+z*math.cos(b)) < 1e-8
print(frames[-1]['angleRad'])
