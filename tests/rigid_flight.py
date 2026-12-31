"""One cube in free flight after an eccentric impulse."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'flight.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, reply = map(json.loads, out.splitlines())
assert created['ok'] and reply['ok'], out
frames = reply['result']['frames']
assert len(frames) == 2
for i, frame in enumerate(frames, 1):
    t = .01*i
    center = [50, 50+1000*t, 50-5000*t*t]
    assert math.dist(frame['centerMM'], center) < 1e-5
    assert math.dist(frame['velocityMps'], [0,1,-10*t]) < 1e-6
    a, b = (frame['points'][key] for key in 'ab')
    edge = [y-x for x,y in zip(a,b)]
    assert math.dist(edge, [100*math.cos(30*t),100*math.sin(30*t),0]) < 1e-4
