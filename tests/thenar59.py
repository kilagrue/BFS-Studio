"""Check the V59 hand, internal interfaces and independent pose samples."""
import json
from pathlib import Path
import sys

folder = Path(sys.argv[1])
for stem, count in [('sample',5), ('hands',2)]:
    commands = (folder / (stem+'.jsonl')).read_text().splitlines()
    model = json.loads((folder / json.loads(commands[0])['file']).read_text())
    units = model['units']
    skin = {frozenset(u['points']) for u in units.values() if u['type']=='quad'}
    for prefix in (['','other_'] if stem=='hands' else ['']):
        for a,b in [('thenarWrist','thenarL1C1'), ('thenarWrist','wristL0C2'),
                    ('thenarWrist','thenarTaper'), ('thenarTaper','wristL1C2')]:
            face = set(units[prefix+a]['points']) & set(units[prefix+b]['points'])
            assert len(face)==4 and frozenset(face) not in skin, (prefix,a,b)
    rows = [json.loads(s) for s in (folder / (stem+'.out')).read_text().splitlines()]
    assert len(rows)==len(commands)==count+1 and all(r['ok'] for r in rows)
    for row in rows[1:]:
        result = row['result']
        assert result['converged'] and result['penetrationMM'] < 0.001
