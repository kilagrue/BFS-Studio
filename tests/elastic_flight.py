"""Load one tetrahedron for 5 ms, then let it rebound."""
import json
from pathlib import Path
import subprocess
import sys

sample = Path(__file__).resolve().parents[1] / 'examples' / 'elastic_flight.jsonl'
out = subprocess.check_output([sys.argv[1]], input=sample.read_bytes())
created, reply = map(json.loads, out.splitlines())
assert created['ok'] and reply['ok'], out[:500]
frames = reply['result']['frames']
assert len(frames) == 100
assert all(f['points']['a'] == [0,0,0] for f in frames)
assert all(f['loaded'] == (i < 5) for i,f in enumerate(frames))
stretch = frames[4]['points']['b'][0]-10
assert stretch > 0 and frames[4]['reactionN']['a'][0] < 0
assert any(f['velocityMps']['b'][0] < 0 for f in frames[5:])
assert abs(frames[-1]['points']['b'][0]-10) < .05*stretch
print(stretch, frames[-1]['points']['b'][0]-10)
