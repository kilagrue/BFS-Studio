"""Check shared material faces and paired pose results from the V58 example."""
import json
from pathlib import Path
import sys

model, *logs = map(Path, sys.argv[1:])
units = json.loads(model.read_text())['units']
skin = {frozenset(u['points']) for u in units.values() if u['type'] == 'quad'}
for a,b in [('thenarBridge','thumbPad0'), ('thenarBridge','webPalmInner'),
            ('thenarBridge','thenarL0C1'), ('thenarL1C1','webPalm')]:
    shared = set(units[a]['points']).intersection(units[b]['points'])
    assert len(shared) == 4 and frozenset(shared) not in skin, (a,b)
for path in logs:
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert len(rows)>1 and all(r['ok'] for r in rows)
    for row in rows[1:]:
        result = row['result']
        assert result['converged'] and result['penetrationMM'] < 0.001
