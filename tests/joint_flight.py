"""A pinned cube spinning about a vertical edge under gravity."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'joint_flight.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, reply = map(json.loads, out.splitlines())
assert created['ok'] and reply['ok'], out
frames = reply['result']['frames']
assert len(frames) == 2
for i,f in enumerate(frames,1):
    angle = .15*i
    x = .05*(math.cos(angle)-math.sin(angle))
    y = .05*(math.sin(angle)+math.cos(angle))
    assert abs(f['angleRad']-angle) < 1e-6
    assert f['points']['a'] == [0,0,0]
    assert math.dist(f['centerMM'], [1000*x,1000*y,50]) < 1e-4
    assert math.dist(f['reactionN'], [-225*x,-225*y,10]) < 1e-5
    assert math.dist(f['reactionCoupleNm'], [21.25*y,-21.25*x,0]) < 1e-5
