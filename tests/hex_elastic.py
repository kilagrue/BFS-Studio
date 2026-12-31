"""A 10 mm cube bonded to a fixed base, loaded along Z."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'hex_elastic.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, static, flight = map(json.loads, out.splitlines())
assert all(x['ok'] for x in (created,static,flight)), out[:1200]
r = static['result']
assert math.isclose(r['volumeRatio'],1.1)
assert math.isclose(r['cauchyPa'][2][2],1050/1.1)
assert math.isclose(sum(r['internalForcesN'][k][2] for k in 'efgh'),-1050/1.1e4)
frames = flight['result']['frames']
assert len(frames)==100
assert all(f['points'][k][2]==0 for f in frames for k in 'abcd')
peak = frames[4]['points']['e'][2]-10
end = frames[-1]['points']['e'][2]-10
assert peak>0 and abs(end)<peak*.05
assert any(f['velocityMps']['e'][2]<0 for f in frames[5:])
print(r['cauchyPa'][2][2],peak,end)
