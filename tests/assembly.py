"""Pull the top face of two stacked 10 mm soft cubes."""
import json
import math
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'assembly.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, flight = map(json.loads, out.splitlines())
assert created['ok'] and flight['ok'], out[:500]
r = flight['result']
m = r['nodeMassKg']
assert len(m) == 12 and math.isclose(sum(m.values()), .002)
assert all(math.isclose(m[k], .00025) for k in 'efgh')
f = r['frames'][4]
assert all(f['points'][k][2] == 0 for k in 'abcd')
assert f['points']['m'][2]-20 > f['points']['e'][2]-10 > 0
assert all(f['volumeRatios'][k] > 1 for k in ('pad','top'))
base = sum(v[2] for v in f['reactionN'].values())
assert base < 0
print(f['points']['m'][2]-20, f['points']['e'][2]-10, base)
